#include <exception>
#include <string>
#include <utility>

#include "recorder/message_rules.hpp"
#include "recorder/recorder_impl.hpp"

/// @file
/// @brief Recorder 的写入路径：失败记录、单条消息处理、写线程主循环和停止收尾。
/// @details 本文件的函数只由写线程执行（run/process/finalize 及其失败记录辅助函数），
///          它们通过 mutex 把状态发布给提交线程和 stop() 的等待者。核心顺序不变量：
///          MCAP 消息写入成功后才分配旁路序号并追加旁路行；任何失败只置 latch，不回滚
///          已落盘的消息。
namespace robot_mcap {

    /// @brief 记录一次写入失败。
    /// @details writer_io 区分 MCAP 数据卷（writer_failed）和旁路文件（timing_failed）：
    ///          前者让新提交返回 WriterFailed，后者只让会话最终失败。由写线程调用；函数
    ///          自己获取 mutex，调用点不得同时持有 mutex。finalize 在持有 writer_mutex 时
    ///          调用它，锁顺序仍是 writer_mutex -> mutex。
    void Recorder::Impl::record_failure(
        bool          writer_io,
        const Status& status,
        const Item*   item,
        const char*   action
    ) {
        std::lock_guard lock(mutex);
        if (writer_io) {
            writer_failed = true;
        } else {
            timing_failed = true;
        }
        failed         = true;
        stop_requested = true;
        /// @note 只有 Running 需要转换；finalize 阶段调用时状态已经是 Stopping/Stopped。
        if (state == State::Running) {
            state = State::Stopping;
        }
        /// @note 保留第一个错误作为根因，后续失败只追加诊断，不覆盖它。
        if (primary_error.ok()) {
            primary_error = status;
        }
        detail::Diagnostic diagnostic;
        diagnostic.code     = writer_io ? "writer_io_error" : "timing_io_error";
        diagnostic.severity = "error";
        /// @note item 非空时补上出错消息的通道和时间；finish/rename 等阶段失败没有具体消息。
        if (item) {
            diagnostic.log_time_ns = item->log_time_ns;
            const auto channel     = channels.find(item->channel);
            if (channel != channels.end()) {
                diagnostic.topic = channel->second.topic;
            }
        }
        diagnostic.detail = status.detail;
        diagnostic.action = action;
        diagnostics.push_back(std::move(diagnostic));
        condition.notify_all();
    }

    /// @brief 记录会话级失败。
    /// @details 写线程捕获到异常，或产物（数据卷、旁路）改名失败。不细分 writer/timing，
    ///          只置通用 failed；StopReason 的最终分类在 finalize 里完成。
    void Recorder::Impl::record_session_error(
        const Status& status,
        const char*   code,
        const char*   action
    ) {
        std::lock_guard lock(mutex);
        failed         = true;
        stop_requested = true;
        if (state == State::Running) {
            state = State::Stopping;
        }
        if (primary_error.ok()) {
            primary_error = status;
        }
        detail::Diagnostic diagnostic;
        diagnostic.code     = code;
        diagnostic.severity = "error";
        diagnostic.detail   = status.detail;
        diagnostic.action   = action;
        diagnostics.push_back(std::move(diagnostic));
        condition.notify_all();
    }

    /// @brief 记录产物发布阶段失败。
    /// @details 行为与 record_session_error 相同；独立函数名让调用点明确表达“产物发布
    ///          失败”，diagnostic code 仍由调用者提供。
    void Recorder::Impl::record_publish_failure(
        const Status& status,
        const char*   code,
        const char*   action
    ) {
        record_session_error(status, code, action);
    }

    /// @brief 写线程处理一条消息。
    /// @details 三步顺序不可交换：1) 在 writer_mutex 下写 MCAP；2) 成功后在 mutex 下
    ///          分配从 0 起的 message_ordinal，更新统计和时间范围；3) 按规则追加旁路行。
    ///          先写 MCAP 后写旁路：旁路失败时消息已经落盘，会话记为 failed 即可；反过来
    ///          会留下指向不存在消息的旁路行，读取端无法重建关联。
    void Recorder::Impl::process(Item item) {
        Status status;
        {
            std::lock_guard writer_lock(writer_mutex);
            /// @details writer_failed 在 mutex 下发布，但写线程不应依赖它：本线程锁下的
            ///          writer->is_open() 才是权威状态。已关闭说明会话此前已失败，这条消息直接
            ///          丢弃，剩余队列也不会再处理。
            if (!writer->is_open()) {
                return;
            }
            MessageView view;
            view.log_time_ns     = item.log_time_ns;
            view.publish_time_ns = item.publish_time_ns;
            view.data            = item.data.data();
            view.size            = item.data.size();
            view.sequence        = item.sequence;
            view.source_clock    = item.source_clock;
            status               = writer->write(item.channel, view);
        }
        if (!status.ok()) {
            record_failure(true, status, &item);
            return;
        }

        std::uint64_t ordinal = 0;
        {
            std::lock_guard lock(mutex);
            /// @details 序号在写入成功后分配：0 起、跨通道递增、只给成功写入的消息，因此与
            ///          MCAP 物理 Message 顺序一致。process 只由写线程执行，先读后加是安全的。
            ordinal = statistics.writer_processed;
            ++statistics.writer_processed;
            /// @note 清单的 first/last_log_time_ns 取已写消息的最小/最大值，与提交顺序无关。
            if (!first_log_time_ns || item.log_time_ns < *first_log_time_ns) {
                first_log_time_ns = item.log_time_ns;
            }
            if (!last_log_time_ns || item.log_time_ns > *last_log_time_ns) {
                last_log_time_ns = item.log_time_ns;
            }
        }

        /// @details 规则见 message_rules.hpp：有源时钟必写，PerMessage 回填必写。
        ///          回填指写 MCAP 时 publish_time 使用了 log_time，读取端靠该标记区分。
        const bool publish_time_fallback = !item.publish_time_ns;
        const bool needs_timing_row      = detail::requires_timing_row(
            item.policy,
            item.publish_time_ns.has_value(),
            item.source_clock.has_value()
        );
        if (needs_timing_row) {
            try {
                artifacts->append_timing_row(
                    ordinal,
                    item.channel,
                    publish_time_fallback,
                    item.source_clock
                );
            } catch (const std::exception& error) {
                /// @details 旁路失败不回滚已写入的 MCAP 消息：置 timing_failed 后 run 停止接收，
                ///          已写出的旁路前缀保留为 .partial，由 finalize 决定是否改名。
                record_failure(
                    false,
                    {"append_timing", artifacts->timing_partial_path(), error.what()},
                    &item
                );
            } catch (...) {
                record_failure(
                    false,
                    {"append_timing",
                     artifacts->timing_partial_path(),
                     "unknown timing write error"},
                    &item
                );
            }
        }
    }

    /// @brief 写线程主循环与停止协议。
    /// @details 正常 stop：stop_requested 置位后继续排空队列，队列空才退出；失败：任一
    ///          latch 置位立即退出并丢弃剩余队列，继续写只会产生失败会话；无论从哪条
    ///          路径退出都调用 finalize()，保证 stop() 的 future 一定就绪。
    /// @warning run 声明为 noexcept；若失败处理本身在分配诊断时抛异常会触发 terminate，
    ///          这是故障路径的已知限制。
    void Recorder::Impl::run() noexcept {
        try {
            for (;;) {
                Item item;
                {
                    std::unique_lock lock(mutex);
                    /// @details 等待条件与下面的退出判断保持一致。入队用 notify_one；停止和失败
                    ///          路径用 notify_all。
                    condition.wait(lock, [this] {
                        return !queue.empty() || stop_requested || writer_failed || timing_failed;
                    });
                    /// @note 失败优先于队列：即使还有消息也不再写。
                    if (failed || writer_failed || timing_failed) {
                        break;
                    }
                    if (!queue.empty()) {
                        /// @note 出队即从预算扣除；Item 头和容器开销本来就不在 queue_bytes 里。
                        item = std::move(queue.front());
                        queue.pop_front();
                        queue_bytes -= item.data.size();
                    } else if (stop_requested) {
                        break;
                    }
                }
                process(std::move(item));
                {
                    std::lock_guard lock(mutex);
                    /// @note process 可能刚置位失败，再检查一次，避免多处理一条消息。
                    if (failed || writer_failed || timing_failed) {
                        break;
                    }
                }
            }
        } catch (const std::exception& error) {
            /// @note 写线程不能让异常逃逸到 join：记录会话错误后照常 finalize。
            record_session_error(
                {"recorder_thread", session_directory, error.what()},
                "recorder_thread_error",
                "retain_partial_and_reject_new_messages"
            );
        } catch (...) {
            record_session_error(
                {"recorder_thread", session_directory, "unknown recorder thread error"},
                "recorder_thread_error",
                "retain_partial_and_reject_new_messages"
            );
        }
        finalize();
    }

    /// @brief 停止收尾，按磁盘契约的顺序发布全部产物。
    /// @details 由写线程调用且只调用一次。顺序不能随意调整：1) 冻结提交计数，之后到达
    ///          的提交不再进入将被发布的统计；2) finish() 写完 MCAP 结构，成功后才把
    ///          .mcap.partial 改名为正式文件；3) 关闭旁路文件；4) 仅当数据卷已正式发布
    ///          时才给旁路改名，否则会得到引用不存在数据卷的旁路；5) 计算旁路摘要，失败
    ///          则保留文件但把 digest 标为未知；6) 取数据卷大小，在 mutex 下一次性复制
    ///          统计、通道和诊断；7) 发布清单，Sync 模式的同步结果决定 durability_state；
    ///          8) 设置 Stopped、清空队列，最后 set_value 唤醒所有 stop()。
    ///          任一步失败都不回滚更早成功的产物，只通过文件状态、reason 和 diagnostics
    ///          表达，这样部分产物仍可供诊断。
    /// @return 本次录制的最终停止结果。
    StopResult Recorder::Impl::finalize() noexcept {
        StopResult result;
        try {
            bool timing_was_failed = false;
            {
                /// @note 必须先冻结再读取；否则快照之后到达的 rejected 会让清单与内存不一致。
                std::lock_guard lock(mutex);
                counters_frozen   = true;
                timing_was_failed = timing_failed;
            }
            const std::filesystem::path data_path_partial = artifacts->data_partial_path();
            const std::filesystem::path data_path_final   = artifacts->data_final_path();

            bool data_finalized = false;
            {
                std::lock_guard writer_lock(writer_mutex);
                /// @details is_open() 覆盖“正常未关闭”和“因致命错误已被放弃”两种状态；只有它仍
                ///          打开时 finish() 才有意义。这里在 writer_mutex 内调用 record_failure
                ///          是允许的：它只取 mutex，符合锁顺序。
                if (writer && writer->is_open()) {
                    const Status finished = writer->finish();
                    if (finished.ok()) {
                        data_finalized = true;
                    } else {
                        record_failure(true, finished, nullptr);
                    }
                }
            }

            if (data_finalized) {
                /// @note 改名失败只影响发布状态：字节仍留在 .partial，data_finalized 保持 false。
                const Status renamed = artifacts->finalize_data();
                if (!renamed.ok()) {
                    record_publish_failure(renamed, "publish_io_error");
                    data_finalized = false;
                }
            }

            /// @details 即使早前 append 失败也尝试 close，释放句柄；timing_was_failed 决定后续
            ///          是否允许改名。timing_complete 为 false 时旁路保留 .partial 供诊断。
            bool         timing_complete = !timing_was_failed;
            const Status timing_closed   = artifacts->close_timing();
            if (!timing_closed.ok()) {
                record_failure(false, timing_closed, nullptr);
                timing_complete = false;
            }
            if (timing_complete) {
                /// @note 数据卷未完成时 finalize_timing 不会改名，只剩旁路的会话没有意义。
                const Status timing_renamed = artifacts->finalize_timing(data_finalized);
                if (!timing_renamed.ok()) {
                    record_publish_failure(timing_renamed, "publish_io_error");
                }
            }

            detail::TimingFacts timing = artifacts->timing_facts(data_finalized);
            if (!timing.sha256_ok) {
                /// @details 保留旁路文件并引用未知摘要，而不是静默丢掉已有证据；同时会置
                ///          timing_failed，让会话终态为 failed。
                record_failure(
                    false,
                    {"hash_timing", timing.path, "could not hash the completed timing sidecar"},
                    nullptr,
                    "report_unknown_digest"
                );
            }

            const auto data_path = data_finalized ? data_path_final : data_path_partial;
            /// @details 大小只用于清单元数据；读不到时不阻断发布，文件标记为 present=false，
            ///          最终 file_state 为 Unknown。
            std::uint64_t data_bytes        = 0;
            bool          data_file_present = true;
            try {
                data_bytes = file_system->file_size(data_path);
            } catch (...) {
                data_file_present = false;
            }

            /// @details 在 mutex 下一次性拍快照：之后提交线程再改动计数或诊断也不会影响
            ///          已序列化的清单。
            detail::ManifestInput input;
            input.session_id     = options.session_id;
            input.data.path      = data_path;
            input.data.finalized = data_finalized;
            input.data.present   = data_file_present;
            input.data.bytes =
                data_file_present ? std::optional<std::uint64_t>(data_bytes) : std::nullopt;
            input.timing          = timing;
            input.durability_mode = options.durability;
            {
                std::lock_guard lock(mutex);
                /// @details 会话 finalized 要求数据卷完成且没有任何失败 latch；时间证据不完整或
                ///          产物改名失败都会让会话为 failed，即使 MCAP 本身完整。
                input.session_finalized = data_finalized && !failed;
                /// @note 数据卷完成时最终消息数等于 writer_processed；否则总量未知，填 null。
                input.data.message_count =
                    data_finalized ? std::optional<std::uint64_t>(statistics.writer_processed)
                                   : std::nullopt;
                input.data.first_log_time_ns = data_finalized ? first_log_time_ns : std::nullopt;
                input.data.last_log_time_ns  = data_finalized ? last_log_time_ns : std::nullopt;
                input.statistics             = statistics;
                input.statistics.finalized_messages =
                    data_finalized ? std::optional<std::uint64_t>(statistics.writer_processed)
                                   : std::nullopt;
                input.channels.assign(channels.begin(), channels.end());
                input.diagnostics = diagnostics;
            }

            /// @details publish_manifest 不抛异常；返回的错误包括清单读写失败和 Sync 模式的同步
            ///          失败。清单可能已经发布而 error 仍非空，二者要分开看。
            const detail::PublishResult published = artifacts->publish_manifest(input);

            /// @note 完成 -> Finalized；有文件但未完成 -> Partial；连文件都读不到 -> Unknown。
            result.file_state = data_finalized
                                    ? FileState::Finalized
                                    : (data_file_present ? FileState::Partial : FileState::Unknown);
            /// @details Close 模式不承诺持久化。Sync 模式只有整套发布和同步无错才算 Confirmed；
            ///          清单发布发生在最后一次目录同步之前，见 session-v1 §4。
            if (options.durability == DurabilityMode::Sync) {
                result.durability_state =
                    published.error.ok() ? DurabilityState::Confirmed : DurabilityState::Failed;
            } else {
                result.durability_state = DurabilityState::NotRequested;
            }

            {
                std::lock_guard lock(mutex);
                /// @note error 取根因：优先 primary_error，否则用发布错误。
                result.error = primary_error;
                if (result.error.ok()) {
                    result.error = published.error;
                }
                /// @details reason 按“写失败 > 旁路失败 > 其他已记录失败 > 清单发布失败 > 主动
                ///          停止”取第一条命中。Sync 同步失败（错误不在 write_manifest/
                ///          rename_manifest 上）目前会落到 Requested，调用方需结合
                ///          durability_state 判断。
                if (writer_failed) {
                    result.reason = StopReason::WriterFailure;
                } else if (timing_failed) {
                    result.reason = StopReason::TimingFailure;
                } else if (failed) {
                    result.reason = StopReason::PublishFailure;
                } else if (
                    !published.error.ok() && (published.error.operation == "write_manifest" ||
                                              published.error.operation == "rename_manifest")
                ) {
                    result.reason = StopReason::PublishFailure;
                } else {
                    result.reason = StopReason::Requested;
                }
                /// @details 此后 submit 一律被拒绝（Stopped 或 WriterFailed）；失败时队列可能
                ///          仍有残留，这里释放。
                state = State::Stopped;
                queue.clear();
                queue_bytes = 0;
            }
        } catch (const std::exception& error) {
            /// @details 兜底：收尾中抛异常也要给出可判定结果。磁盘状态未知，保守报 Partial；
            ///          Sync 模式报 Failed，避免把未确认的持久化报成成功。
            result.file_state       = FileState::Partial;
            result.durability_state = options.durability == DurabilityMode::Sync
                                          ? DurabilityState::Failed
                                          : DurabilityState::NotRequested;
            result.reason           = StopReason::PublishFailure;
            result.error            = {"finalize", session_directory, error.what()};
            std::lock_guard lock(mutex);
            state = State::Stopped;
        } catch (...) {
            result.file_state       = FileState::Partial;
            result.durability_state = options.durability == DurabilityMode::Sync
                                          ? DurabilityState::Failed
                                          : DurabilityState::NotRequested;
            result.reason           = StopReason::PublishFailure;
            result.error            = {"finalize", session_directory, "unknown finalize error"};
            std::lock_guard lock(mutex);
            state = State::Stopped;
        }

        /// @details 唯一一次 set_value，放在 try/catch 之外，保证异常路径也唤醒等待者。
        ///          之后 stop_async() 返回的 future 立即可取。
        promise.set_value(result);
        return result;
    }

}  // namespace robot_mcap
