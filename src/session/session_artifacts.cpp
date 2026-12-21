/// @file
/// @brief session_artifacts.hpp 的实现。文件系统副作用全部集中在这里，顺序是契约的一部分。
/// @details 创建：建父目录 → 独占建会话目录 →（Sync）sync 父目录 → 写 config 临时文件 →
///          rename；收尾：finish MCAP → rename 数据卷 → 关闭旁路 →（数据卷成功时）rename
///          旁路 → 写 manifest 临时文件 →（Sync）sync 数据卷/旁路/config/临时清单 →
///          rename manifest →（Sync）sync 会话目录和父目录。
///          所有 rename 目标都在本对象独占创建的会话目录内，旧会话保护来自
///          create_directory_exclusive，而不是 rename 的覆盖语义（POSIX rename 会静默替换目标）。

#include "session/session_artifacts.hpp"

#include <stdexcept>
#include <string>
#include <utility>

#include "session/documents.hpp"

namespace robot_mcap::detail {

    SessionArtifacts::SessionArtifacts(
        std::shared_ptr<FileSystem> file_system,
        std::filesystem::path       session_directory,
        std::string                 session_id,
        FileOptions                 file_options,
        std::uint64_t               queue_byte_limit,
        DurabilityMode              durability_mode,
        std::string                 writer_version
    )
        : file_system_(std::move(file_system)),
          directory_(std::move(session_directory)),
          parent_directory_(directory_.parent_path()),
          /// @note 文件名是 v1 磁盘契约的固定值：数据卷从 0000 开始，活动文件带 .partial，
          ///       清单先写 manifest.json.tmp 再 rename。改名要同步读取端和恢复/诊断工具。
          data_partial_(directory_ / "data_0000.mcap.partial"),
          data_final_(directory_ / "data_0000.mcap"),
          timing_partial_(directory_ / "data_0000.timing.ndjson.partial"),
          timing_final_(directory_ / "data_0000.timing.ndjson"),
          config_(directory_ / kConfigFileName),
          manifest_(directory_ / "manifest.json"),
          manifest_temp_(directory_ / "manifest.json.tmp"),
          session_id_(std::move(session_id)),
          file_options_(std::move(file_options)),
          queue_byte_limit_(queue_byte_limit),
          durability_mode_(durability_mode),
          writer_version_(std::move(writer_version)) {
    }

    void SessionArtifacts::create() {
        /// @note 父目录可能尚不存在；随后独占创建会话目录。已存在时不删除、不接管：旧会话必须
        ///       原样保留，调用方得到明确的 start 错误。
        file_system_->create_directories(parent_directory_);
        if (!file_system_->create_directory_exclusive(directory_)) {
            throw std::runtime_error(
                "session directory already exists: " + directory_.generic_string()
            );
        }
        created_directory_ = true;

        if (durability_mode_ == DurabilityMode::Sync) {
            /// @note 契约要求新建目录时同步父目录，保证目录项本身落盘。失败不立即中止：录制仍可
            ///       继续，错误存进 initial_sync_error_，由 publish_manifest 随停止结果返回，
            ///       最终让 Sync 模式的 stop 失败。
            try {
                file_system_->sync_directory(parent_directory_);
            } catch (const std::exception& error) {
                initial_sync_error_ = {"sync_directory", parent_directory_, error.what()};
            } catch (...) {
                initial_sync_error_ = {
                    "sync_directory",
                    parent_directory_,
                    "unknown parent sync error"
                };
            }
        }

        /// @note 配置先写临时文件再 rename，读取端不会看到写了一半的 recording-config.json。
        ///       rename 失败时删掉临时文件再抛出；会话目录本身由 cleanup_after_failed_start 处理。
        const auto     config_temp = directory_ / (std::string(kConfigFileName) + ".tmp");
        ConfigSnapshot snapshot;
        snapshot.session_id       = session_id_;
        snapshot.chunk_size_bytes = file_options_.chunk_size_bytes;
        snapshot.queue_byte_limit = queue_byte_limit_;
        snapshot.durability_mode  = durability_mode_;
        snapshot.writer_version   = writer_version_;
        write_file(*file_system_, config_temp, render_config_json(snapshot));
        try {
            file_system_->rename(config_temp, config_);
        } catch (...) {
            file_system_->remove(config_temp);
            throw;
        }
    }

    void SessionArtifacts::cleanup_after_failed_start() noexcept {
        /// @note 只在本次新建了目录时清理。若目录已存在，create() 会在置位前抛错，这里直接返回，
        ///       不会碰旧会话里的任何文件。
        if (!created_directory_) {
            return;
        }
        /// @note 按已知文件名逐个删除；remove 不抛异常。出现未知文件会让最后的目录删除失败，
        ///       现场原样保留，属于有意的 best-effort 行为（契约第 4 节：故障时保留已有文件）。
        file_system_->remove(manifest_temp_);
        file_system_->remove(config_);
        file_system_->remove(directory_ / (std::string(kConfigFileName) + ".tmp"));
        file_system_->remove(data_partial_);
        file_system_->remove(timing_partial_);
        file_system_->remove(directory_);
    }

    void SessionArtifacts::append_timing_row(
        std::uint64_t                     ordinal,
        ChannelId                         channel,
        bool                              publish_time_fallback,
        const std::optional<SourceClock>& source_clock
    ) {
        /// @note 延迟创建：只有确实需要写行时才产生旁路文件，符合“仅在有逐消息证据时生成”的契约。
        ///       创建是独占的：同名 .partial 已存在说明路径冲突或上次会话残留，直接抛给调用方。
        if (!timing_sink_) {
            timing_sink_    = file_system_->create_exclusive(timing_partial_);
            timing_created_ = true;
        }
        /// @note ordinal 由写线程分配，从 0 开始、跨通道递增，行顺序对应 MCAP 物理 Message 顺序，
        ///       而不是调用方提交顺序。先写整行再自增计数：写失败时行数不包含未写完的行，
        ///       但文件里可能留下半行；此时会话停在失败状态，清单只会把它标成 partial/unknown，
        ///       不会当成完整证据。
        const std::string line =
            render_timing_row(ordinal, channel, publish_time_fallback, source_clock);
        timing_sink_->write(reinterpret_cast<const std::byte*>(line.data()), line.size());
        ++timing_rows_;
    }

    Status SessionArtifacts::close_timing() noexcept {
        /// @note 重复调用是安全的：sink 已释放时直接返回成功。
        if (!timing_sink_) {
            return {};
        }
        /// @note 即使 close 失败也释放 sink，避免析构时再次 abandon 掩盖错误；返回失败只表示
        ///       关闭动作失败，已写入的行仍保留给失败清单引用。
        try {
            timing_sink_->close();
            timing_sink_.reset();
            return {};
        } catch (const std::exception& error) {
            timing_sink_.reset();
            return {"close_timing", timing_partial_, error.what()};
        } catch (...) {
            timing_sink_.reset();
            return {"close_timing", timing_partial_, "unknown timing close error"};
        }
    }

    TimingFacts SessionArtifacts::timing_facts(bool data_finalized) const {
        TimingFacts facts;
        /// @note 0 行视为没有旁路：即使 .partial 文件存在（例如创建后写入失败），也不写 timing
        ///       条目，读取端不会引用没有证据的文件。
        if (!timing_created_ || timing_rows_ == 0) {
            return facts;
        }
        facts.present = true;
        /// @note path 反映 rename 是否成功；未完成时指向 *.partial，清单仍能引用已有字节。
        facts.path      = timing_renamed_ ? timing_final_ : timing_partial_;
        facts.row_count = timing_rows_;
        /// @note 只有数据卷和旁路都完成 rename，行数与摘要才构成完整证据。
        facts.finalized = timing_renamed_ && data_finalized;
        /// @note 摘要按当前文件内容计算；失败不算致命，sha256_ok=false 让调用方补诊断。
        try {
            facts.sha256 = file_system_->file_sha256(facts.path);
        } catch (...) {
            facts.sha256_ok = false;
        }
        return facts;
    }

    Status SessionArtifacts::finalize_timing(bool data_finalized) {
        if (!timing_created_) {
            return {};
        }
        /// @note 0 行时契约要求旁路不存在，因此删除空文件。当前调用路径下写入异常会置
        ///       timing_failed 并跳过本函数，这个分支是防御性的，防止将来错误处理变化后留下空旁路。
        ///       remove 允许失败：最坏情况是留下一个未被清单引用的空 .partial 文件。
        if (timing_rows_ == 0) {
            file_system_->remove(timing_partial_);
            timing_created_ = false;
            return {};
        }
        /// @note 数据卷没完成时不能把旁路 rename 成最终名：那会让它看起来是完整证据。
        ///       保留 *.partial，由清单标成 partial，符合“保留产物并记录故障”的契约。
        if (!data_finalized) {
            return {};
        }
        try {
            file_system_->rename(timing_partial_, timing_final_);
            timing_renamed_ = true;
            return {};
        } catch (const std::exception& error) {
            return {"rename", timing_partial_, error.what()};
        } catch (...) {
            return {"rename", timing_partial_, "unknown timing rename error"};
        }
    }

    Status SessionArtifacts::finalize_data() {
        /// @note 只在 MCAP writer finish 成功后调用。目标应是全新目录中不存在的名字；若 rename
        ///       失败（例如目标已存在或文件系统限制），返回 Status，数据留在 .partial，调用方
        ///       把文件状态降级为 partial/unknown，不抛出。
        try {
            file_system_->rename(data_partial_, data_final_);
            data_renamed_ = true;
            return {};
        } catch (const std::exception& error) {
            return {"rename", data_partial_, error.what()};
        } catch (...) {
            return {"rename", data_partial_, "unknown data rename error"};
        }
    }

    PublishResult SessionArtifacts::publish_manifest(const ManifestInput& input) noexcept {
        PublishResult result;
        /// @note 第一步写临时文件；失败直接返回，不会 rename 出半份清单。write_file 独占创建，
        ///       失败时自行删除临时文件。
        try {
            write_file(*file_system_, manifest_temp_, render_manifest_json(input));
        } catch (const std::exception& error) {
            result.error = {"write_manifest", manifest_temp_, error.what()};
            return result;
        } catch (...) {
            result.error = {"write_manifest", manifest_temp_, "unknown manifest write error"};
            return result;
        }

        /// @note 创建会话时父目录 sync 失败已记在 initial_sync_error_：它要求 Sync 模式 stop 失败，
        ///       但契约不允许因此阻止发布清单，所以作为初始错误保留、继续发布。
        result.error = initial_sync_error_;

        /// @note 只保留第一个失败：更早的错误更接近根因，后续 sync 失败不覆盖它。
        const auto first_error = [&result](Status status) {
            if (result.error.ok() && !status.ok()) {
                result.error = std::move(status);
            }
        };

        /// @note 顺序是契约的一部分，test_sync_targets 锁定：数据卷 → 旁路（如有）→ 配置 →
        ///       临时清单，且只在 Sync 模式执行。先让清单引用的所有内容落盘，再发布清单。
        if (input.durability_mode == DurabilityMode::Sync) {
            first_error(sync_file_checked(input.data.path));
            if (input.timing.present) {
                first_error(sync_file_checked(input.timing.path));
            }
            first_error(sync_file_checked(config_));
            first_error(sync_file_checked(manifest_temp_));
        }

        /// @note 发布点：临时文件与目标同目录，rename 不跨文件系统，所以读取端只会看到“没有清单”
        ///       或“完整清单”两种状态，不会读到写了一半的 manifest.json。
        ///       rename 失败时临时文件保留供诊断工具识别，manifest_published 保持 false。
        try {
            file_system_->rename(manifest_temp_, manifest_);
            result.manifest_published = true;
        } catch (const std::exception& error) {
            /// @note 发布失败比之前的持久化错误更严重，覆盖返回值里的错误。
            result.error = {"rename_manifest", manifest_temp_, error.what()};
            return result;
        } catch (...) {
            result.error = {"rename_manifest", manifest_temp_, "unknown manifest rename error"};
            return result;
        }

        /// @note 发布后才 sync 会话目录和父目录（仅 Sync 模式）。因此“文件存在”不能证明
        ///       Sync 已确认，调用方必须以 stop 结果的 durability_state 为准（契约第 4 节）。
        if (input.durability_mode == DurabilityMode::Sync) {
            first_error(sync_directory_checked(directory_));
            first_error(sync_directory_checked(parent_directory_));
        }
        return result;
    }

    /// @brief noexcept 边界：publish_manifest 必须是 noexcept，所有异常在这里折成 Status。
    /// @details operation 和 path 保持原样；测试按这两项断言失败来源。
    Status SessionArtifacts::sync_file_checked(const std::filesystem::path& path) noexcept {
        try {
            file_system_->sync_file(path);
            return {};
        } catch (const std::exception& error) {
            return {"sync_file", path, error.what()};
        } catch (...) {
            return {"sync_file", path, "unknown sync error"};
        }
    }

    Status SessionArtifacts::sync_directory_checked(const std::filesystem::path& path) noexcept {
        try {
            file_system_->sync_directory(path);
            return {};
        } catch (const std::exception& error) {
            return {"sync_directory", path, error.what()};
        } catch (...) {
            return {"sync_directory", path, "unknown sync error"};
        }
    }

}  // namespace robot_mcap::detail
