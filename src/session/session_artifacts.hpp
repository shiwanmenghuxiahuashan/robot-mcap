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

namespace robot_mcap::detail {

    // 拥有一个会话目录及其文件的发布顺序：只负责创建、sync、rename 和删除，
    // 文本格式全部在 documents.cpp。这样格式测试不需要录制器，录制器测试不需要解析 JSON。
    //
    // 线程模型：create() 在 Recorder::start() 的调用线程执行，其余方法由写线程串行调用
    // （start 失败后的 cleanup 也在调用线程，早于写线程创建）。本类不加锁，不能并发使用。
    // 前提：file_system 非空，session_directory 是本次会话的新目录；所有方法都只在
    // “目录由本对象独占创建”这一假设下安全。
    class SessionArtifacts {
       public:
        // 只计算路径并保存配置，不做 I/O；真正创建目录在 create()。
        SessionArtifacts(
            std::shared_ptr<FileSystem> file_system,
            std::filesystem::path       session_directory,
            std::string                 session_id,
            FileOptions                 file_options,
            std::uint64_t               queue_byte_limit,
            DurabilityMode              durability_mode,
            std::string                 writer_version
        );

        // 路径 getter 返回 v1 固定的文件名；布局见 docs/contracts/session-v1.md。
        // 返回引用指向成员，生命周期与本对象一致。
        const std::filesystem::path& directory() const noexcept {
            return directory_;
        }
        const std::filesystem::path& data_partial_path() const noexcept {
            return data_partial_;
        }
        const std::filesystem::path& data_final_path() const noexcept {
            return data_final_;
        }
        const std::filesystem::path& timing_partial_path() const noexcept {
            return timing_partial_;
        }
        const std::filesystem::path& timing_final_path() const noexcept {
            return timing_final_;
        }
        const std::filesystem::path& config_path() const noexcept {
            return config_;
        }

        // 独占创建会话目录并写配置快照。目录已存在、父路径不可建、配置写入或 rename 失败
        // 时抛出异常；调用方必须随后调用 cleanup_after_failed_start()（见 recorder.cpp）。
        void create();

        // start() 失败后的尽力清理，不抛异常。只在本次确实新建了目录时才删除；
        // 若目录在 create() 前已存在，则保留原样，避免删掉旧会话。
        void cleanup_after_failed_start() noexcept;

        // 时间旁路：第一次调用时独占创建 *.partial，之后逐行追加。任意 I/O 失败都以异常
        // 抛出，由写线程记录 timing_failed 并停止接收新消息。
        // ordinal 由写线程按物理 Message 顺序分配；本类不校验连续性，也不校验与 MCAP 一致。
        void append_timing_row(
            std::uint64_t                     ordinal,
            ChannelId                         channel,
            bool                              publish_time_fallback,
            const std::optional<SourceClock>& source_clock
        );
        // 关闭旁路 sink；没写过行时是空操作。返回失败也保留文件内容，供失败清单引用。
        Status close_timing() noexcept;
        // 只读快照，应在 close_timing() 之后调用；未写过行时 present=false。
        // 哈希失败不抛出，而是 sha256_ok=false，由调用方补诊断并仍引用文件。
        TimingFacts timing_facts(bool data_finalized) const;
        // 前提：已调用 close_timing()。0 行时删除空旁路；data_finalized=false 时保留
        // *.partial 不 rename。rename 失败返回 Status 且旁路留在 partial，清单据此写
        // state="partial"。
        Status finalize_timing(bool data_finalized);

        // 把 data_0000.mcap.partial 改名为 data_0000.mcap。只应在 MCAP writer finish 成功后
        // 调用；rename 失败返回 Status 并保留 partial，不抛出。
        Status finalize_data();

        // 写 manifest.json.tmp →（Sync 模式）按数据卷、旁路、配置、临时清单的顺序 sync →
        // rename 为 manifest.json → sync 会话目录和父目录。noexcept，所有失败折进返回值。
        // manifest_published 只代表 rename 完成，不代表目录 sync 成功。
        PublishResult publish_manifest(const ManifestInput& input) noexcept;

       private:
        // 把 FileSystem 的异常折成 Status；operation/path 会原样进入 StopResult.error。
        Status sync_file_checked(const std::filesystem::path& path) noexcept;
        Status sync_directory_checked(const std::filesystem::path& path) noexcept;

        std::shared_ptr<FileSystem> file_system_;
        // 以下路径在构造时固定；文件名是 v1 磁盘契约，改名会让读取端和恢复工具找不到产物。
        std::filesystem::path directory_;
        std::filesystem::path parent_directory_;
        std::filesystem::path data_partial_;
        std::filesystem::path data_final_;
        std::filesystem::path timing_partial_;
        std::filesystem::path timing_final_;
        std::filesystem::path config_;
        std::filesystem::path manifest_;
        std::filesystem::path manifest_temp_;
        std::string           session_id_;
        FileOptions           file_options_;
        std::uint64_t         queue_byte_limit_;
        DurabilityMode        durability_mode_;
        std::string           writer_version_;

        // 旁路状态机：timing_created_ 表示 .partial 已创建；timing_renamed_ 表示已改名为
        // 最终名；timing_rows_ 只在整行写成功后自增。timing_sink_ 延迟到第一行才创建。
        std::unique_ptr<OutputSink> timing_sink_;
        bool                        timing_created_ = false;
        bool                        timing_renamed_ = false;
        std::uint64_t               timing_rows_    = 0;
        // created_directory_ 区分“本次新建”和“已存在被拒绝”，决定 cleanup 是否允许删目录。
        bool created_directory_ = false;
        bool data_renamed_      = false;
        // 创建会话时父目录 sync 的失败。按契约它要让 Sync 模式 stop 失败，但不能阻止继续
        // 录制和发布清单，因此保存到这里，由 publish_manifest 统一返回。
        Status initial_sync_error_;
    };

}  // namespace robot_mcap::detail
