#pragma once

/// @file
/// @brief 公共值类型：录制器、会话产物、插件运行时和 ROS 适配共用的数据形状。
/// @details 本文件 header-only，只描述数据，不含 I/O、锁或生命周期；拷贝这些值不产生副作用。
///          ChannelSpec 和 SourceClock 的字段进入已发布会话的落盘契约
///          （docs/contracts/session-v1.md），修改前先确认兼容性。

#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <map>
#include <memory>
#include <optional>
#include <string>

namespace robot_mcap {

    class FileSystem;

    /// @brief MCAP Channel ID，从 1 开始；0 表示未注册或无效。
    /// @details 分配由写入器完成，调用方只能使用 register_channel() 返回的值。
    using ChannelId = std::uint16_t;

    /// @brief 会话文件在清单发布前如何持久化。
    /// @details 放在这里而不是 recorder.hpp，让 session 模块能描述录制结果，同时不需要包含
    ///          录制器 API。Close 只关闭文件；Sync 在发布前后同步文件和目录，结果由
    ///          StopResult 报告。
    enum class DurabilityMode {
        Close,  ///< 只关闭文件。
        Sync    ///< 发布前后同步文件和目录。
    };

    /// @brief 统一错误返回。
    /// @details operation 为空表示成功；path 是出错的操作对象（可能为空），detail 是给人看的
    ///          失败原因。判断成功用 ok()，不要比较 detail 文本。
    struct Status {
        std::string           operation;  ///< 出错的操作名；空表示成功。
        std::filesystem::path path;       ///< 出错的操作对象，可能为空。
        std::string           detail;     ///< 人读的失败原因。

        /// @brief 是否成功。
        /// @return operation 为空时为 true。
        bool ok() const noexcept {
            return operation.empty();
        }
    };

    /// @brief MCAP Schema 原文。
    /// @details name 和 encoding 必须非空且是 UTF-8；data 原样写入，不做 UTF-8 校验。没有
    ///          Schema 时用 std::nullopt，表示 MCAP 的 schema_id = 0。
    struct SchemaSpec {
        std::string name;      ///< Schema 名称。
        std::string encoding;  ///< Schema 编码，例如 ros2msg。
        std::string data;      ///< Schema 原文。
    };

    /// @brief 通道对 publish_time_ns 的约束，录制时逐条校验，不符合的提交被拒绝。
    /// @details SourceRequired 每条都必须提供真实源发布时间；LogTimeOnly 每条都必须缺省并
    ///          回填 log_time；PerMessage 允许混合，缺省的那条会在时间旁路里留一行证据。
    enum class PublishTimePolicy {
        SourceRequired,  ///< 每条都必须提供真实源发布时间。
        LogTimeOnly,     ///< 每条都必须缺省并回填 log_time。
        PerMessage       ///< 允许混合，缺省时在旁路留证据。
    };

    /// @brief 载荷之外提供的原始设备时钟值。
    /// @details unit 只允许 ns、us、ms 或 tick，以保证 v1 能无损表达；clock_id、meaning、
    ///          epoch 必须非空且是 UTF-8。v1 把它原样写进时间旁路，不会据此推导
    ///          MessageView::publish_time_ns；源时间能表示成 Unix epoch 纳秒时，调用方另行
    ///          填写 publish_time_ns。
    struct SourceClock {
        std::string   clock_id;   ///< 时钟标识。
        std::uint64_t value = 0;  ///< 时钟读数。
        std::string   unit;       ///< 单位：ns、us、ms 或 tick。
        std::string   meaning;    ///< 读数含义。
        std::string   epoch;      ///< 纪元描述。
    };

    /// @brief 注册通道的描述。
    /// @details topic 和 message_encoding 必须非空且是 UTF-8，最长 2^32-1 字节。同一会话内用
    ///          相同 topic 和完全相同的描述重复注册会复用已有通道；编码、Schema、发布策略
    ///          或 metadata 有任何差异都拒绝混写。metadata 原样写进 MCAP Channel 记录，供不
    ///          认识 manifest.json 的读取端使用。ROS 2 适配层用它携带 offered_qos_profiles，
    ///          这样只拿到 .mcap 时 QoS 也不丢。
    struct ChannelSpec {
        std::string               topic;                                         ///< 通道 topic。
        std::string               message_encoding;                              ///< 消息编码。
        std::optional<SchemaSpec> schema;                                        ///< 可选 Schema。
        PublishTimePolicy publish_time_policy = PublishTimePolicy::LogTimeOnly;  ///< 发布时间策略。
        std::map<std::string, std::string> metadata;  ///< 写入 MCAP Channel 记录的键值对。
    };

    /// @brief 一次提交的只读视图。
    /// @details data 只在调用返回前有效，submit_copy() 会立即复制；data 为空时 size 必须为 0。
    ///          sequence 优先保存数据源的原生序号，没有时填 0；不要用录制端生成的序号冒充
    ///          源端序号，缺失率结论只认可信的源端计数（见 session-v1 第 2 节）。
    ///          publish_time_ns 缺失时 MCAP 写 log_time；回填是否需要旁路证据由通道策略决定，
    ///          携带 source_clock 时无论策略都会写入旁路行。
    struct MessageView {
        std::uint64_t                log_time_ns;      ///< 记录时间，Unix epoch 纳秒。
        std::optional<std::uint64_t> publish_time_ns;  ///< 可选真实源发布时间。
        const std::byte*             data;             ///< 载荷指针，只在调用期间有效。
        std::size_t                  size;             ///< 载荷字节数。
        std::uint32_t                sequence = 0;     ///< 数据源原生序号，没有填 0。
        std::optional<SourceClock>   source_clock;     ///< 可选原始设备时钟值。
    };

    /// @brief MCAP 数据文件的打开选项。
    struct FileOptions {
        /// @brief MCAP Chunk 的目标大小，单位字节，必须大于 0；默认 1 MiB。
        std::uint64_t chunk_size_bytes = 1024 * 1024;
        /// @brief 可选 I/O 接缝。为空时使用原生文件系统。
        std::shared_ptr<FileSystem> file_system;
    };

}  // namespace robot_mcap
