#pragma once

/// @file
/// @brief 录制核心的公共 API。
///
/// 一个 Recorder 对应一个会话目录、一条有界队列和一个写线程。停止时排空队列、
/// 完成 MCAP、关闭时间旁路并按顺序发布清单。
///
/// 磁盘形状和发布语义见 docs/contracts/session-v1.md。实现位于 src/recorder/。
/// 调用方为每次录制新建实例，生命周期结束后不再复用。

#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <future>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include "robot_mcap/io.hpp"
#include "robot_mcap/mcap_file.hpp"
#include "robot_mcap/types.hpp"

/// @brief robot-mcap 的公共 API。
namespace robot_mcap {

    /// @brief 载荷所有权交给录制器的消息。
    /// @details 成功提交后录制器接管 data；拒绝时 data 保持原样。
    ///          除 data 外，字段语义与 MessageView 相同。
    struct OwnedMessage {
        /// @brief 采集入口时间，Unix epoch 纳秒。
        std::uint64_t log_time_ns = 0;
        /// @brief 可选的真实源发布时间，Unix epoch 纳秒。
        std::optional<std::uint64_t> publish_time_ns;
        /// @brief 数据源原生序号；没有可信序号时填 0。
        std::uint32_t sequence = 0;
        /// @brief 可选原始设备时钟值；v1 原样写入时间旁路。
        std::optional<SourceClock> source_clock;
        /// @brief 载荷；成功提交后所有权转移给录制器。
        std::vector<std::byte> data;
    };

    /// @brief 一次录制的配置。
    struct RecorderOptions {
        /// @brief 会话目录的父目录。
        /// @details 会话目录为 absolute(parent_directory) / session_id。
        std::filesystem::path parent_directory;

        /// @brief 会话 ID，同时用作会话目录名。
        /// @pre 1 到 64 个 ASCII 字母、数字、下划线或连字符，首字符为字母或数字。
        /// @pre 会话目录不能已存在；旧会话不会被复用或覆盖。
        std::string session_id;

        /// @brief 等待写入的载荷字节上限，默认 64 MiB。
        /// @warning 这是载荷预算，不是进程内存上限。Item、deque 和分配器开销不计入；
        ///          小消息多时进程内存会明显更高。
        /// @note 超出上限的提交返回 SubmitError::QueueFull。单条消息超过整个预算时
        ///       永远不会被接受。
        std::uint64_t queue_byte_limit = 64ULL * 1024 * 1024;

        /// @brief MCAP 数据文件的打开选项。
        /// @note 其中的 file_system 会被 RecorderOptions::file_system 覆盖。
        FileOptions file_options;

        /// @brief 会话产物的持久化模式。
        /// @details Close 只关闭文件。Sync 额外建目录时同步父目录，发布前同步数据、时间旁路、
        ///          配置和清单临时文件，发布后同步会话目录与父目录；结果由
        ///          StopResult::durability_state 报告。
        /// @warning Sync 同步失败会让停止整体失败，即使 MCAP 结构完整。
        DurabilityMode durability = DurabilityMode::Close;

        /// @brief 所有会话产物的 I/O 接缝，覆盖 file_options.file_system。
        /// @note 为空时使用原生文件系统。
        std::shared_ptr<FileSystem> file_system;
    };

    /// @brief 注册或提交失败的原因。
    /// @details 已启动录制器上的 QueueFull、Stopped 和 WriterFailed 计入清单的 rejected 总数；
    ///          InvalidArgument 是调用方错误，从未启动时的 Stopped 也不计入源消息拒绝数。
    /// @note 停止收尾冻结计数器后，新的提交即使被拒绝也不再计数。
    enum class SubmitError {
        None,             ///< 没有错误。
        QueueFull,        ///< 队列载荷预算已满，或单条消息超过整个会话预算。
        Stopped,          ///< 录制器尚未启动或已停止接收。
        WriterFailed,     ///< MCAP 数据卷写入失败，录制器拒绝新消息。
        InvalidArgument,  ///< 调用方参数错误，不计入 rejected。
    };

    /// @brief 一次提交的结果。
    struct SubmitResult {
        SubmitError error = SubmitError::None;  ///< 失败原因；None 表示成功。
        /// @brief 被拒绝时说明具体原因和会话路径；成功时为空，未启动时会话路径为空。
        Status status;

        /// @brief 是否成功。
        /// @return error == SubmitError::None 时为 true。
        bool ok() const noexcept {
            return error == SubmitError::None;
        }
    };

    /// @brief 数据卷的最终状态。
    enum class FileState {
        Unknown,    ///< 无法确认数据文件是否存在。
        Partial,    ///< 只留下 .partial 文件。
        Finalized,  ///< MCAP 完整并且已重命名为正式文件。
    };

    /// @brief 持久化请求的实际结果。
    enum class DurabilityState {
        NotRequested,  ///< 没有请求持久化，对应 Close 模式。
        Confirmed,     ///< 持久化确认，调用方可以依赖。
        Failed,        ///< 同步或发布失败，持久化无法确认。
    };

    /// @brief 停止由谁触发。
    /// @details Requested 表示调用方主动停止；NotStarted 表示从未启动。
    ///          WriterFailure、TimingFailure、PublishFailure、StartFailure 表示停止
    ///          由相应故障引起。
    /// @warning Sync 的 sync_file 或 sync_directory 失败会让 durability_state=Failed，
    ///          但 reason 仍可能是 Requested。判断停止是否成功要看 error.ok() 和
    ///          durability_state，不能只看 reason。
    enum class StopReason {
        Requested,       ///< 调用方主动停止。
        WriterFailure,   ///< MCAP 数据卷写入失败。
        TimingFailure,   ///< 时间旁路写入失败。
        PublishFailure,  ///< 清单发布或收尾失败。
        StartFailure,    ///< start() 失败。
        NotStarted,      ///< 从未启动。
    };

    /// @brief 一次录制的最终结果。
    struct StopResult {
        /// @brief 数据文件的最终状态。
        FileState file_state = FileState::Unknown;
        /// @brief 持久化请求的实际结果；Close 模式下恒为 NotRequested。
        DurabilityState durability_state = DurabilityState::NotRequested;
        /// @brief 停止由谁触发。
        StopReason reason = StopReason::Requested;
        /// @brief 阻止干净停止的第一个失败；已发布清单里可能还有额外诊断。
        Status error;

        /// @brief 是否没有错误。
        /// @return error.ok() 为 true。
        /// @note 只表示没有错误；Sync 模式还要单独确认
        ///       durability_state == DurabilityState::Confirmed。
        bool ok() const noexcept {
            return error.ok();
        }
    };

    /// @brief 一个录制器拥有一个会话、一条有界队列和一个写线程。
    /// @note start()、register_channel()、submit_*() 和 stop_*() 可从不同线程调用；
    ///       内部用互斥量串行化状态，调用方不需要额外加锁。
    /// @warning 对象销毁时不得有其他线程在调用。
    class Recorder {
       public:
        /// @brief 构造录制器；只保存配置，不创建会话目录。
        /// @param options 录制配置。
        explicit Recorder(RecorderOptions options);

        /// @brief 若写线程已启动，析构执行停止并 join 写线程；从未启动时不做 I/O。
        /// @warning 可能阻塞到队列排空、MCAP 收尾和磁盘同步完成。
        ~Recorder();

        /// @brief 录制器不可拷贝。
        Recorder(const Recorder&) = delete;
        /// @brief 录制器不可拷贝赋值。
        Recorder& operator=(const Recorder&) = delete;

        /// @brief 校验选项、独占创建会话目录、写出配置快照、打开 .partial 数据文件并启动写线程。
        /// @pre 同一实例只能调用一次。
        /// @return 成功时返回空 Status。重复调用返回错误；首次 start() 失败后录制器不可用，
        ///         之后 stop() 返回 StopReason::StartFailure。
        Status start();

        /// @brief 返回会话使用的绝对父目录。
        /// @return start() 之前返回解析后的 parent_directory 选项；start() 之后返回
        ///         已创建的会话父目录。
        std::filesystem::path parent_directory() const;

        /// @brief 注册一个通道。
        /// @param[in] spec 通道描述。topic 和 message_encoding 必须非空且是 UTF-8。
        /// @param[out] id 成功时写入非 0 的 ChannelId；相同描述复用同一 ID。
        /// @return 成功时返回空 Status。描述不合法、topic 描述冲突或通道 ID 耗尽只拒绝本次
        ///         注册，会话继续；底层 I/O 失败会置位失败 latch 并停止接收消息，之后提交
        ///         返回 WriterFailed；已写入的内容仍尽力落盘，并在清单诊断里记录。
        Status register_channel(const ChannelSpec& spec, ChannelId& id);

        /// @brief 复制载荷后入队，返回前完成复制。
        /// @param[in] channel 已注册的通道 ID。
        /// @param[in] message 只读视图；data 只在调用期间有效。
        /// @return 成功时 error == None。拒绝时 status 说明原因，且不复制任何字节。
        SubmitResult submit_copy(ChannelId channel, MessageView message);

        /// @brief 把载荷所有权转移给录制器后入队。
        /// @param[in] channel 已注册的通道 ID。
        /// @param[in,out] message 右值消息；只有结果被接受时才转移 data 的所有权。
        /// @return 成功时 error == None。拒绝时调用方的 buffer 保持原样，可以重试。
        SubmitResult submit_owned(ChannelId channel, OwnedMessage&& message);

        /// @brief 停止接收新消息，并返回排空队列、完成写入和发布产物的共享结果。
        /// @details stop() 等待同一个结果。写线程或时间旁路失败时录制器自行收尾，
        ///          这个 future 无需 stop 调用也会就绪。
        /// @note 从未 start() 时返回已就绪的错误结果（NotStarted），不消耗录制器；
        ///       start() 失败后返回缓存的 StartFailure。
        /// @warning 析构会执行 stop 并 join 写线程，可能阻塞到队列排空、MCAP 收尾或同步
        ///          完成。
        /// @return 最终停止结果的共享 future。
        std::shared_future<StopResult> stop_async();

        /// @brief 等待并返回停止结果。
        /// @details 与 stop_async() 返回同一个结果。
        /// @return 最终停止结果。
        StopResult stop();

       private:
        struct Impl;
        std::unique_ptr<Impl> impl_;  ///< 实现体。
    };

}  // namespace robot_mcap
