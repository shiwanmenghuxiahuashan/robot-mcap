#pragma once

// 公共值类型：录制器、会话产物、插件运行时和 ROS 适配共用的数据形状。
// 本文件 header-only，只描述数据，不含 I/O、锁或生命周期；拷贝这些值不产生副作用。
// ChannelSpec 和 SourceClock 的字段进入已发布会话的落盘契约（docs/contracts/session-v1.md），
// 修改前先确认兼容性。

#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <map>
#include <memory>
#include <optional>
#include <string>

namespace robot_mcap {

    class FileSystem;

    // MCAP Channel ID，从 1 开始；0 表示未注册或无效。
    // 分配由写入器完成，调用方只能使用 register_channel() 返回的值。
    using ChannelId = std::uint16_t;

    // 会话文件在清单发布前如何持久化。
    // 放在这里而不是 recorder.hpp，让 session 模块能描述录制结果，
    // 同时不需要包含录制器 API。
    // Close 只关闭文件；Sync 在发布前后同步文件和目录，结果由 StopResult 报告。
    enum class DurabilityMode { Close, Sync };

    // 统一错误返回。operation 为空表示成功；path 是出错的操作对象（可能为空），
    // detail 是给人看的失败原因。判断成功用 ok()，不要比较 detail 文本。
    struct Status {
        std::string           operation;
        std::filesystem::path path;
        std::string           detail;

        bool ok() const noexcept {
            return operation.empty();
        }
    };

    // MCAP Schema 原文。name 和 encoding 必须非空且是 UTF-8；data 原样写入，
    // 不做 UTF-8 校验。没有 Schema 时用 std::nullopt，表示 MCAP 的 schema_id = 0。
    struct SchemaSpec {
        std::string name;
        std::string encoding;
        std::string data;
    };

    // 通道对 publish_time_ns 的约束，录制时逐条校验，不符合的提交被拒绝：
    // SourceRequired 每条都必须提供真实源发布时间；LogTimeOnly 每条都必须缺省并回填
    // log_time；PerMessage 允许混合，缺省的那条会在时间旁路里留一行证据。
    enum class PublishTimePolicy { SourceRequired, LogTimeOnly, PerMessage };

    // 载荷之外提供的原始设备时钟值。unit 只允许 ns、us、ms 或 tick，
    // 以保证 v1 能无损表达；clock_id、meaning、epoch 必须非空且是 UTF-8。
    // v1 把它原样写进时间旁路，不会据此推导 MessageView::publish_time_ns；
    // 源时间能表示成 Unix epoch 纳秒时，调用方另行填写 publish_time_ns。
    struct SourceClock {
        std::string   clock_id;
        std::uint64_t value = 0;
        std::string   unit;
        std::string   meaning;
        std::string   epoch;
    };

    // 注册通道的描述。topic 和 message_encoding 必须非空且是 UTF-8，最长 2^32-1 字节。
    // 同一会话内用相同 topic 和完全相同的描述重复注册会复用已有通道；
    // 编码、Schema、发布策略或 metadata 有任何差异都拒绝混写。
    // metadata 原样写进 MCAP Channel 记录，供不认识 manifest.json 的读取端使用。
    // ROS 2 适配层用它携带 offered_qos_profiles，这样只拿到 .mcap 时 QoS 也不丢。
    struct ChannelSpec {
        std::string                        topic;
        std::string                        message_encoding;
        std::optional<SchemaSpec>          schema;
        PublishTimePolicy                  publish_time_policy = PublishTimePolicy::LogTimeOnly;
        std::map<std::string, std::string> metadata;
    };

    // 一次提交的只读视图。data 只在调用返回前有效，submit_copy() 会立即复制；
    // data 为空时 size 必须为 0。
    // sequence 优先保存数据源的原生序号，没有时填 0；不要用录制端生成的序号冒充
    // 源端序号，缺失率结论只认可信的源端计数（见 session-v1 第 2 节）。
    // publish_time_ns 缺失时 MCAP 写 log_time，是否需要旁路证据由通道策略决定。
    struct MessageView {
        std::uint64_t                log_time_ns;
        std::optional<std::uint64_t> publish_time_ns;
        const std::byte*             data;
        std::size_t                  size;
        std::uint32_t                sequence = 0;
        std::optional<SourceClock>   source_clock;
    };

    struct FileOptions {
        // MCAP Chunk 的目标大小，单位字节，必须大于 0；默认 1 MiB。
        std::uint64_t chunk_size_bytes = 1024 * 1024;
        // 可选 I/O 接缝。为空时使用原生文件系统。
        std::shared_ptr<FileSystem> file_system;
    };

}  // namespace robot_mcap
