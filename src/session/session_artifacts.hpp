#pragma once

#include <cstdint>
#include <filesystem>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include "robot_mcap/io.hpp"
#include "robot_mcap/types.hpp"
#include "session/manifest.hpp"

/// @file
/// @brief 会话目录及其文件发布顺序的持有者；文本格式在 documents.cpp。
namespace robot_mcap::detail {

    /// @brief 拥有一个会话目录及其文件的发布顺序。
    /// @details 只负责创建、sync、rename 和删除，文本格式全部在 documents.cpp。这样格式
    ///          测试不需要录制器，录制器测试不需要解析 JSON。
    ///
    ///          线程模型：create() 在 Recorder::start() 的调用线程执行，其余方法由写线程
    ///          串行调用（start 失败后的 cleanup 也在调用线程，早于写线程创建）。本类不加
    ///          锁，不能并发使用。前提：file_system 非空，session_directory 是本次会话的
    ///          新目录；所有方法都只在“目录由本对象独占创建”这一假设下安全。
    class SessionArtifacts {
       public:
        /// @brief 计算全部 v1 路径并保存配置，不做 I/O。
        /// @details 真正创建目录在 create()。
        /// @param file_system 所有文件操作的接缝。
        /// @param session_directory 本会话目录的绝对路径。
        /// @param session_id 会话 ID。
        /// @param file_options 数据卷打开选项。
        /// @param queue_byte_limit 队列载荷字节预算，写入配置快照。
        /// @param durability_mode 持久化模式。
        /// @param writer_version 上游 MCAP 版本串，写入配置快照。
        SessionArtifacts(
            std::shared_ptr<FileSystem> file_system,
            std::filesystem::path       session_directory,
            std::string                 session_id,
            FileOptions                 file_options,
            std::uint64_t               queue_byte_limit,
            DurabilityMode              durability_mode,
            std::string                 writer_version
        );

        /// @brief 返回会话目录。
        /// @details 路径 getter 返回 v1 固定的文件名；布局见 docs/contracts/session-v1.md。
        ///          返回引用指向成员，生命周期与本对象一致。
        /// @return 会话目录绝对路径。
        const std::filesystem::path& directory() const noexcept {
            return directory_;
        }
        /// @brief 返回数据卷活动文件名（*.partial）。
        /// @return 数据卷 partial 路径。
        const std::filesystem::path& data_partial_path() const noexcept {
            return data_partial_;
        }
        /// @brief 返回数据卷正式文件名。
        /// @return 数据卷最终路径。
        const std::filesystem::path& data_final_path() const noexcept {
            return data_final_;
        }
        /// @brief 返回时间旁路活动文件名（*.partial）。
        /// @return 旁路 partial 路径。
        const std::filesystem::path& timing_partial_path() const noexcept {
            return timing_partial_;
        }
        /// @brief 返回时间旁路正式文件名。
        /// @return 旁路最终路径。
        const std::filesystem::path& timing_final_path() const noexcept {
            return timing_final_;
        }
        /// @brief 返回配置快照文件路径。
        /// @return recording-config.json 路径。
        const std::filesystem::path& config_path() const noexcept {
            return config_;
        }

        /// @brief 独占创建会话目录并写配置快照。
        /// @details 目录已存在、父路径不可建、配置写入或 rename 失败时抛出异常；调用方
        ///          必须随后调用 cleanup_after_failed_start()（见 recorder.cpp）。
        void create();

        /// @brief start() 失败后的尽力清理。
        /// @details 不抛异常。只在本次确实新建了目录时才删除；若目录在 create() 前已存在，
        ///          则保留原样，避免删掉旧会话。
        void cleanup_after_failed_start() noexcept;

        /// @brief 追加一行时间旁路。
        /// @details 第一次调用时独占创建 *.partial，之后逐行追加。任意 I/O 失败都以异常
        ///          抛出，由写线程记录 timing_failed 并停止接收新消息。ordinal 由写线程按
        ///          物理 Message 顺序分配；本类不校验连续性，也不校验与 MCAP 一致。
        /// @param ordinal 物理 Message 序号。
        /// @param channel 通道 ID。
        /// @param publish_time_fallback 本条是否回填 publish_time。
        /// @param source_clock 可选的源时钟描述。
        void append_timing_row(
            std::uint64_t                     ordinal,
            ChannelId                         channel,
            bool                              publish_time_fallback,
            const std::optional<SourceClock>& source_clock
        );
        /// @brief 关闭旁路 sink。
        /// @details sink 不存在时（从未写过行或已经关闭）是空操作。返回失败也保留文件内容，
        ///          供失败清单引用。
        /// @return 关闭结果。
        Status close_timing() noexcept;
        /// @brief 返回时间旁路只读快照。
        /// @details 应在 close_timing() 之后调用；未写过行时 present=false。哈希失败不抛出，
        ///          而是 sha256_ok=false，由调用方补诊断并仍引用文件。
        /// @param data_finalized 数据卷是否已完成发布。
        /// @return 旁路事实快照。
        TimingFacts timing_facts(bool data_finalized) const;
        /// @brief 完成时间旁路发布。
        /// @pre 已调用 close_timing()。
        /// @details 0 行时删除空旁路；data_finalized=false 时保留 *.partial 不 rename。
        ///          rename 失败返回 Status 且旁路留在 partial，清单据此写 state="partial"
        ///          （若摘要也失败则写 "unknown"）。
        /// @param data_finalized 数据卷是否已完成发布。
        /// @return 成功时为空 Status。
        Status finalize_timing(bool data_finalized);

        /// @brief 把 data_0000.mcap.partial 改名为 data_0000.mcap。
        /// @details 只应在 MCAP writer finish 成功后调用；rename 失败返回 Status 并保留
        ///          partial，不抛出。
        /// @return 成功时为空 Status。
        Status finalize_data();

        /// @brief 写出并发布 manifest.json。
        /// @details 写 manifest.json.tmp →（Sync 模式）按数据卷、旁路、配置、临时清单的顺序
        ///          sync → rename 为 manifest.json →（Sync 模式）sync 会话目录和父目录。
        ///          noexcept，所有失败折进返回值。manifest_published 只代表 rename 完成，
        ///          不代表目录 sync 成功。
        /// @param input 清单渲染所需的全部事实。
        /// @return 发布结果。
        PublishResult publish_manifest(const ManifestInput& input) noexcept;

       private:
        /// @brief 把 FileSystem 的异常折成 Status。
        /// @details 返回的 operation/path 保持原样；测试按这两项断言失败来源，是否进入
        ///          StopResult.error 取决于它是否为本次发布保留的首个失败。
        /// @param path 要同步的文件。
        /// @return 成功时为空 Status。
        Status sync_file_checked(const std::filesystem::path& path) noexcept;
        /// @brief 把 FileSystem 的异常折成 Status。
        /// @param path 要同步的目录。
        /// @return 成功时为空 Status。
        Status sync_directory_checked(const std::filesystem::path& path) noexcept;

        std::shared_ptr<FileSystem> file_system_;  ///< 文件操作接缝，非空。
        /// @brief 以下路径在构造时固定。
        /// @details 文件名是 v1 磁盘契约，改名会让读取端和恢复工具找不到产物。
        std::filesystem::path directory_;
        /// @brief 会话目录的父目录。
        std::filesystem::path parent_directory_;
        /// @brief 数据卷活动文件名。
        std::filesystem::path data_partial_;
        /// @brief 数据卷正式文件名。
        std::filesystem::path data_final_;
        /// @brief 时间旁路活动文件名。
        std::filesystem::path timing_partial_;
        /// @brief 时间旁路正式文件名。
        std::filesystem::path timing_final_;
        /// @brief 配置快照文件路径。
        std::filesystem::path config_;
        /// @brief 清单正式文件名。
        std::filesystem::path manifest_;
        /// @brief 清单临时文件名。
        std::filesystem::path manifest_temp_;
        std::string           session_id_;        ///< 会话 ID。
        FileOptions           file_options_;      ///< 数据卷打开选项。
        std::uint64_t         queue_byte_limit_;  ///< 队列载荷字节预算。
        DurabilityMode        durability_mode_;   ///< 持久化模式。
        std::string           writer_version_;    ///< 上游 MCAP 版本串。

        /// @brief 旁路状态机。
        /// @details timing_created_ 表示 .partial 已创建；timing_renamed_ 表示已改名为最终名；
        ///          timing_rows_ 只在整行写成功后自增。timing_sink_ 延迟到第一行才创建。
        std::unique_ptr<OutputSink> timing_sink_;
        /// @brief 旁路 .partial 是否已创建。
        bool timing_created_ = false;
        /// @brief 旁路是否已改名为正式名。
        bool timing_renamed_ = false;
        /// @brief 已写成功的旁路行数。
        std::uint64_t timing_rows_ = 0;
        /// @brief 本次是否新建了会话目录。
        /// @details 区分“本次新建”和“已存在被拒绝”，决定 cleanup 是否允许删目录。
        bool created_directory_ = false;
        /// @brief 数据卷是否已改名为正式名。
        bool data_renamed_ = false;
        /// @brief 创建会话时父目录 sync 的失败。
        /// @details 按契约它要让 Sync 模式 stop 失败，但不能阻止继续录制和发布清单，因此
        ///          保存到这里，由 publish_manifest 统一返回。
        Status initial_sync_error_;
    };

}  // namespace robot_mcap::detail
