#pragma once

#include <cstdint>
#include <optional>
#include <string>

#include "robot_mcap/types.hpp"
#include "session/manifest.hpp"

/// @file
/// @brief session v1 的纯文本渲染层：把内存中的事实变成 recording-config.json、
///        manifest.json 和一行 NDJSON 时间旁路。
/// @details 调用方是 session_artifacts 与 recorder 的写线程。关键不变量：不做 I/O、
///          不持有会话状态，输出与 docs/contracts/session-v1.md 一致；字段名、可空性
///          和取值字符串是磁盘契约，改动会破坏进程外读取器和夹具比对。
namespace robot_mcap::detail {

    /// @brief 会话目录创建时一次性捕获的配置值。
    /// @details writer_version 由 mcap 模块以数据传入，本模块因此不 include MCAP 头；
    ///          chunk_size_bytes 和 queue_byte_limit 的单位都是字节。
    struct ConfigSnapshot {
        std::string    session_id;                                ///< 会话 ID，同时是目录名。
        std::uint64_t  chunk_size_bytes = 0;                      ///< MCAP Chunk 目标大小，字节。
        std::uint64_t  queue_byte_limit = 0;                      ///< 队列载荷字节预算。
        DurabilityMode durability_mode  = DurabilityMode::Close;  ///< 持久化模式。
        std::string    writer_version;                            ///< 上游 MCAP 库版本串。
    };

    /// @brief 纯渲染函数：值进、文本出，不做 I/O。
    /// @details 临时文件、sync 和 rename 顺序由调用方负责。这样格式可以和
    ///          tests/fixtures/session-v1/ 逐字节比对，也便于直接测试转义规则。三个函数都
    ///          返回以 '\n' 结尾的完整文本，调用方不再补换行。

    /// @brief 渲染 recording-config.json。
    /// @details 固定字段和固定顺序；profile 恒为空、compression 恒为 none，与 McapFile
    ///          当前单卷配置一致。
    /// @param snapshot 要渲染的配置快照。
    /// @return 以 '\n' 结尾的完整 JSON 文本。
    std::string render_config_json(const ConfigSnapshot& snapshot);
    /// @brief 渲染完整 manifest.json。
    /// @details 顶层 state 只由 input.session_finalized 决定。
    /// @param input 清单渲染所需的全部事实。
    /// @return 以 '\n' 结尾的完整 JSON 文本。
    std::string render_manifest_json(const ManifestInput& input);
    /// @brief 渲染一行时间旁路 NDJSON（含结尾 '\n'）。
    /// @details ordinal 是物理 Message 序号而不是时间排序。
    /// @param ordinal 物理 Message 序号。
    /// @param channel 写入该消息的通道 ID。
    /// @param publish_time_fallback 本条是否回填了 publish_time。
    /// @param source_clock 可选的原始设备时钟描述。
    /// @return 一行紧凑 JSON 文本。
    std::string render_timing_row(
        std::uint64_t                     ordinal,
        ChannelId                         channel,
        bool                              publish_time_fallback,
        const std::optional<SourceClock>& source_clock
    );

}  // namespace robot_mcap::detail
