#pragma once

#include <cstdint>
#include <optional>
#include <string>

#include "robot_mcap/types.hpp"
#include "session/manifest.hpp"

namespace robot_mcap::detail {

    // 本文件是 session v1 的纯文本渲染层：把内存中的事实变成 recording-config.json、
    // manifest.json 和一行 NDJSON 时间旁路。调用方是 session_artifacts 与 recorder 的写线程。
    // 关键不变量：不做 I/O、不持有会话状态，输出与 docs/contracts/session-v1.md 一致；
    // 字段名、可空性和取值字符串是磁盘契约，改动会破坏进程外读取器和夹具比对。

    // 会话目录创建时一次性捕获的配置值。writer_version 由 mcap 模块以数据传入，
    // 本模块因此不 include MCAP 头；chunk_size_bytes 和 queue_byte_limit 的单位都是字节。
    struct ConfigSnapshot {
        std::string    session_id;
        std::uint64_t  chunk_size_bytes = 0;
        std::uint64_t  queue_byte_limit = 0;
        DurabilityMode durability_mode  = DurabilityMode::Close;
        std::string    writer_version;
    };

    // 纯渲染函数：值进、文本出，不做 I/O；临时文件、sync 和 rename 顺序由调用方负责。
    // 这样格式可以和 tests/fixtures/session-v1/ 逐字节比对，也便于直接测试转义规则。
    // 三个函数都返回以 '\n' 结尾的完整文本，调用方不再补换行。

    // 渲染 recording-config.json：固定字段和固定顺序，profile/compression 等为当前实际配置。
    std::string render_config_json(const ConfigSnapshot& snapshot);
    // 渲染完整 manifest.json；顶层 state 只由 input.session_finalized 决定。
    std::string render_manifest_json(const ManifestInput& input);
    // 渲染一行时间旁路 NDJSON（含结尾 '\n'）。ordinal 是物理 Message 序号而不是时间排序。
    std::string render_timing_row(
        std::uint64_t                     ordinal,
        ChannelId                         channel,
        bool                              publish_time_fallback,
        const std::optional<SourceClock>& source_clock
    );

}  // namespace robot_mcap::detail
