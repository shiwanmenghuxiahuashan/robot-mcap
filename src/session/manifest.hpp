#pragma once

#include <cstdint>
#include <filesystem>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include "robot_mcap/types.hpp"

namespace robot_mcap::detail {

    // 会话 v1 的持久化数据形状：录制器在停止时填充，documents.cpp 渲染成文本，
    // 进程外读取器可以只靠 docs/contracts/session-v1.md 从磁盘重建同样的结构。
    //
    // 不变量：本头不出现 recorder、plugin、ROS 2 类型，v1 文件契约只看这一个文件即可解释。
    // 字段名、可空性和取值语义就是 manifest.json 的磁盘契约；改名或改可空性会破坏进程外
    // 读取器、检查工具和 tests/fixtures/session-v1/ 样例，必须同步修改契约文档。

    // manifest.json 的 diagnostics[] 条目。topic 和 log_time_ns 缺失时渲染为 JSON null；
    // code 和 action 是产生方约定的字符串，没有集中枚举，读取端按已知取值解释。
    struct Diagnostic {
        std::string                  code;
        std::string                  severity = "error";
        std::optional<std::string>   topic;
        std::optional<std::uint64_t> log_time_ns;
        std::string                  detail;
        std::string                  action;
    };

    // 单个数据卷的事实快照。path 未 finalize 时指向 *.partial，finalize 后指向最终名，
    // 同时决定 files[].path 和 channels[].file_path。
    // state 由 finalized/present 推出：已 rename → "finalized"，存在但未完成 → "partial"，
    // 不存在或不可信 → "unknown"；未知统计保持 nullopt，渲染成 null（契约第 4 节）。
    struct FileFacts {
        std::filesystem::path        path;
        bool                         finalized = false;
        bool                         present   = true;
        std::optional<std::uint64_t> bytes;
        std::optional<std::uint64_t> message_count;
        std::optional<std::uint64_t> first_log_time_ns;
        std::optional<std::uint64_t> last_log_time_ns;
    };

    // 时间旁路的一次性快照。present 只在确实写过行时为 true；path 在 rename 成功前
    // 指向 *.partial。finalized 要求“数据卷已 finalized 且旁路已 rename”同时成立。
    // sha256_ok 不写进清单，只在哈希失败时让录制器补一条诊断，避免悄悄丢掉已有证据。
    struct TimingFacts {
        bool                       present = false;
        std::filesystem::path      path;
        std::uint64_t              row_count = 0;
        std::optional<std::string> sha256;
        bool                       sha256_ok = true;
        bool                       finalized = false;
    };

    // manifest statistics 的四个计数。accepted/rejected 是提交侧计数；writer_processed
    // 是写线程已处理数（契约允许仍含缓存中的消息）；总量无法确认时 finalized_messages
    // 为 nullopt。
    struct Statistics {
        std::uint64_t                accepted         = 0;
        std::uint64_t                rejected         = 0;
        std::uint64_t                writer_processed = 0;
        std::optional<std::uint64_t> finalized_messages;
    };

    // 渲染一次 manifest 所需的全部输入。session_finalized 决定顶层 state；channels 是
    // 实际注册结果，可能包含录制启动后才发现的新通道，不是启动时请求的列表。
    struct ManifestInput {
        std::string                                    session_id;
        bool                                           session_finalized = false;
        FileFacts                                      data;
        TimingFacts                                    timing;
        std::vector<std::pair<ChannelId, ChannelSpec>> channels;
        Statistics                                     statistics;
        DurabilityMode                                 durability_mode = DurabilityMode::Close;
        std::vector<Diagnostic>                        diagnostics;
    };

    // manifest_published 只在临时清单 rename 成功后为 true，不表示目录 sync 已确认。
    // error 一般保留第一个失败；rename 失败会覆盖更早的持久化错误，顺序见实现文件。
    struct PublishResult {
        bool   manifest_published = false;
        Status error;
    };

    // v1 布局固定此文件名；发布、渲染和失败清理共用，改名会同时破坏读取端、发布路径
    // 和 cleanup_after_failed_start 的清理范围。
    inline constexpr const char* kConfigFileName = "recording-config.json";

}  // namespace robot_mcap::detail
