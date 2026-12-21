#pragma once

#include <cstdint>
#include <filesystem>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include "robot_mcap/types.hpp"

/// @file
/// @brief 会话 v1 的持久化数据形状。
/// @details 录制器在停止时填充，documents.cpp 渲染成文本，进程外读取器可以只靠
///          docs/contracts/session-v1.md 从磁盘重建同样的结构。
///
///          不变量：本头不出现 recorder、plugin、ROS 2 类型，v1 文件契约只看这一个
///          文件即可解释。字段名、可空性和取值语义就是 manifest.json 的磁盘契约；
///          改名或改可空性会破坏进程外读取器、检查工具和 tests/fixtures/session-v1/
///          样例，必须同步修改契约文档。
namespace robot_mcap::detail {

    /// @brief manifest.json 的 diagnostics[] 条目。
    /// @details topic 和 log_time_ns 缺失时渲染为 JSON null；code 和 action 是产生方约定
    ///          的字符串，没有集中枚举，读取端按已知取值解释。
    struct Diagnostic {
        std::string                  code;                ///< 诊断代码。
        std::string                  severity = "error";  ///< 严重程度。
        std::optional<std::string>   topic;               ///< 相关通道，可空。
        std::optional<std::uint64_t> log_time_ns;         ///< 相关消息时间，可空。
        std::string                  detail;              ///< 人读说明。
        std::string                  action;              ///< 动作字符串。
    };

    /// @brief 单个数据卷的事实快照。
    /// @details path 未 finalize 时指向 *.partial，finalize 后指向最终名，同时决定
    ///          files[].path 和 channels[].file_path。state 由 finalized/present 推出：
    ///          已 rename → "finalized"，存在但未完成 → "partial"，无法确认存在 →
    ///          "unknown"；未知统计保持 nullopt，渲染成 null（契约第 4 节）。
    struct FileFacts {
        std::filesystem::path        path;               ///< 当前路径，可能是 .partial。
        bool                         finalized = false;  ///< 是否已 rename 为正式文件。
        bool                         present   = true;   ///< 文件是否可确认存在。
        std::optional<std::uint64_t> bytes;              ///< 文件大小，可空。
        std::optional<std::uint64_t> message_count;      ///< 消息总数，可空。
        std::optional<std::uint64_t> first_log_time_ns;  ///< 最早 log_time，可空。
        std::optional<std::uint64_t> last_log_time_ns;   ///< 最晚 log_time，可空。
    };

    /// @brief 时间旁路的一次性快照。
    /// @details present 只在确实写过行时为 true；path 在 rename 成功前指向 *.partial。
    ///          finalized 要求“数据卷已 finalized 且旁路已 rename”同时成立。sha256_ok
    ///          不写进清单，只在哈希失败时让录制器补一条诊断，避免悄悄丢掉已有证据。
    struct TimingFacts {
        bool                       present = false;    ///< 是否写过旁路行。
        std::filesystem::path      path;               ///< 当前路径，可能是 .partial。
        std::uint64_t              row_count = 0;      ///< 已写行数。
        std::optional<std::string> sha256;             ///< 文件摘要，哈希失败时为空。
        bool                       sha256_ok = true;   ///< 摘要是否成功算出。
        bool                       finalized = false;  ///< 数据卷与旁路是否都已完成发布。
    };

    /// @brief manifest statistics 的四个计数。
    /// @details accepted/rejected 是提交侧计数；writer_processed 是写线程已处理数（契约
    ///          允许仍含缓存中的消息）；总量无法确认时 finalized_messages 为 nullopt。
    struct Statistics {
        std::uint64_t                accepted         = 0;  ///< 提交被接受数。
        std::uint64_t                rejected         = 0;  ///< 提交被拒绝数。
        std::uint64_t                writer_processed = 0;  ///< 写线程已处理数。
        std::optional<std::uint64_t> finalized_messages;    ///< 最终落盘数，可空。
    };

    /// @brief 渲染一次 manifest 所需的全部输入。
    /// @details session_finalized 决定顶层 state；channels 是实际注册结果，可能包含录制
    ///          启动后才发现的新通道，不是启动时请求的列表。
    struct ManifestInput {
        std::string session_id;                                           ///< 会话 ID。
        bool        session_finalized = false;                            ///< 会话是否干净完成。
        FileFacts   data;                                                 ///< 数据卷事实。
        TimingFacts timing;                                               ///< 旁路事实。
        std::vector<std::pair<ChannelId, ChannelSpec>> channels;          ///< 实际注册通道。
        Statistics                                     statistics;        ///< 会话计数。
        DurabilityMode          durability_mode = DurabilityMode::Close;  ///< 持久化模式。
        std::vector<Diagnostic> diagnostics;                              ///< 失败诊断。
    };

    /// @brief 一次清单发布的返回值。
    /// @details manifest_published 只在临时清单 rename 成功后为 true，不表示目录 sync
    ///          已确认。error 一般保留第一个失败；写临时清单或 rename 清单失败会覆盖更早的
    ///          持久化错误，顺序见实现文件。
    struct PublishResult {
        bool   manifest_published = false;  ///< 清单是否已 rename 到正式名。
        Status error;                       ///< 清单发布阶段的失败，成功时为空。
    };

    /// @brief v1 布局固定的配置文件名。
    /// @details 发布、渲染和失败清理共用；改名会同时破坏读取端、发布路径和
    ///          cleanup_after_failed_start 的清理范围。
    inline constexpr const char* kConfigFileName = "recording-config.json";

}  // namespace robot_mcap::detail
