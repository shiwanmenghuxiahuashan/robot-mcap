#include <stdexcept>
#include <string>
#include <system_error>
#include <utility>

#include "mcap/writer_version.hpp"
#include "recorder/message_rules.hpp"
#include "recorder/recorder_impl.hpp"

/// @file
/// @brief Recorder 的控制路径实现：启动、通道注册、提交入队和停止请求。
/// @details 写线程主体与收尾在 recorder_writer.cpp，共享状态定义在 recorder_impl.hpp。
///          这些函数可能从不同线程并发调用，内部各自加锁；需要同时碰 writer 和状态时
///          固定先取 writer_mutex 再取 mutex，任何路径都不得反向获取。
namespace robot_mcap {
    namespace {

        /// @brief 构造一个已就绪的停止结果 future。
        /// @details stop_async() 在从未启动或启动失败时必须返回一个已就绪的 future。
        ///          这里先造 promise 再 share，避免返回悬空对象或让调用方区分两种分支。
        std::shared_future<StopResult> ready_future(StopResult result) {
            std::promise<StopResult> promise;
            auto                     future = promise.get_future().share();
            promise.set_value(std::move(result));
            return future;
        }

    }  // namespace
    /// @brief 校验选项、创建会话目录并启动写线程。
    /// @details 整个函数持有 mutex 做磁盘操作：此时还没有写线程，submit/stop 会短暂
    ///          等待，换来状态发布的简单性。
    /// @pre 最多调用一次；parent_directory、session_id 和队列/分块预算必须有效。
    /// @pre 成功后写线程开始运行，调用者必须最终 stop() 或依赖析构等待。
    /// @return 成功时返回空 Status。失败时返回 Status，并尽力删除本次创建的会话目录，
    ///         之后不能重新启动。
    Status Recorder::Impl::start() {
        std::lock_guard lock(this->mutex);
        /// @note 一个 Recorder 对应一个会话：重复启动（包括失败后的重试）直接拒绝。
        if (this->start_attempted) {
            return {"start", this->session_directory, "start has already been attempted"};
        }
        this->start_attempted = true;

        /// @note 会话 ID 同时是目录名；先校验，避免非法字符进入路径。
        if (!detail::valid_session_id(this->options.session_id)) {
            this->start_error = {
                "start",
                {},
                "session_id must be 1-64 ASCII letters, digits, '_' or '-' and start with a letter "
                "or "
                "digit"
            };
            return this->start_error;
        }
        /// @note 空父目录经 absolute() 会落到进程当前目录，要求调用方显式指定。
        if (this->options.parent_directory.empty()) {
            this->start_error = {"start", {}, "parent directory is required"};
            return this->start_error;
        }
        /// @note 原生路径里嵌入 NUL 会让系统调用静默截断路径，在拼目录前拒绝。
        if (this->options.parent_directory.native().find(std::filesystem::path::value_type{}) !=
            std::filesystem::path::string_type::npos) {
            this->start_error = {
                "start",
                this->options.parent_directory,
                "parent directory contains an embedded NUL"
            };
            return this->start_error;
        }
        /// @note 零预算会让任何非空消息都判 QueueFull；配置错误在启动时暴露。
        if (this->options.queue_byte_limit == 0) {
            this->start_error = {"start", {}, "queue byte limit must be positive"};
            return this->start_error;
        }
        /// @details 契约要求开启分块（session-v1 §2），McapFile::open 也会拒绝 0。
        ///          这里先失败，避免已经创建会话目录后才在打开 writer 时出错。
        if (this->options.file_options.chunk_size_bytes == 0) {
            this->start_error = {"start", {}, "chunk size must be positive"};
            return this->start_error;
        }

        try {
            /// @details 用绝对路径：清单、诊断和 Status 里记录的路径不受进程 chdir 影响。
            ///          create() 以独占方式建目录，已存在即失败，因此不会覆盖旧会话。
            this->file_system =
                this->options.file_system ? this->options.file_system : native_file_system();
            this->session_directory = std::filesystem::absolute(this->options.parent_directory) /
                                      this->options.session_id;
            this->artifacts         = std::make_shared<detail::SessionArtifacts>(
                this->file_system,
                this->session_directory,
                this->options.session_id,
                this->options.file_options,
                this->options.queue_byte_limit,
                this->options.durability,
                std::string(detail::mcap_writer_version())
            );
            this->artifacts->create();

            FileOptions file_options = this->options.file_options;
            file_options.file_system = this->file_system;
            this->writer             = std::make_unique<McapFile>();
            const auto opened =
                this->writer->open(this->artifacts->data_partial_path(), file_options);
            if (!opened.ok()) {
                /// @note 打开失败转成异常，与目录创建、线程创建失败共用下面的清理路径。
                throw std::runtime_error(opened.operation + ": " + opened.detail);
            }

            /// @details 先建立停止结果通道并发布 Running，再创建线程；期间一直持锁，所以写线程
            ///          第一次取锁时看到完整状态，start() 返回后 submit 立刻可以入队。
            this->promise = std::promise<StopResult>();
            this->future  = this->promise.get_future().share();
            this->state   = State::Running;
            this->started = true;
            this->thread  = std::thread([this] { this->run(); });
            return {};
        } catch (const std::exception& error) {
            /// @details 启动失败：释放 writer（关闭已打开的文件），尽力删除本次创建的文件和
            ///          目录，再发布 Stopped。started 保持 false，stop_async 返回 start_error。
            this->start_error = {"start", this->session_directory, error.what()};
            this->state       = State::Stopped;
            this->started     = false;
            this->writer.reset();
            if (this->artifacts) {
                this->artifacts->cleanup_after_failed_start();
            }
            this->artifacts.reset();
            return this->start_error;
        }
    }

    /// @brief 在 writer 与本地 channels 表里同时登记一个通道。
    /// @details writer_mutex 与 mutex 必须同时持有：writer 的通道表和这里的 channels
    ///          映射要一致更新，否则 submit 可能拿到一个 writer 还不认识的 ID。获取顺序
    ///          见文件头；写线程取出队列元素后只单独取 mutex，不存在反向嵌套。
    /// @note 描述冲突只拒绝本次注册，底层 I/O 失败会置位失败 latch 并停止接收消息。
    Status Recorder::Impl::register_channel(const ChannelSpec& spec, ChannelId& id) {
        /// @note 失败时输出参数保持 0；成功时 McapFile 返回从 1 开始的通道号。
        id = 0;
        std::lock_guard writer_lock(this->writer_mutex);
        std::lock_guard state_lock(this->mutex);
        /// @note Stopping/Stopped 后 writer 可能已关闭，不再接受新通道。
        if (this->state != State::Running) {
            return {
                "register_channel",
                this->session_directory,
                "recorder is not accepting channels"
            };
        }
        /// @note 公共 API 层面的形状校验；McapFile 内部还会按 MCAP 文本约束复核一次。
        if (!detail::valid_channel_spec(spec)) {
            return {
                "register_channel",
                this->session_directory,
                "invalid topic, encoding, schema or metadata"
            };
        }
        const Status status = this->writer->register_channel(spec, id);
        if (!status.ok()) {
            id = 0;
            if (!this->writer->is_open()) {
                /// @details 致命错误：McapFile 已关闭，会话无法继续。这里内联置位而不是调用
                ///          record_failure()，因为本线程已持有 mutex，而那个函数会再次加锁。
                this->writer_failed  = true;
                this->failed         = true;
                this->stop_requested = true;
                this->state          = State::Stopping;
                if (this->primary_error.ok()) {
                    this->primary_error = status;
                }
                detail::Diagnostic diagnostic;
                diagnostic.code   = "writer_io_error";
                diagnostic.topic  = spec.topic;
                diagnostic.detail = status.detail;
                diagnostic.action = "retain_partial_and_reject_new_messages";
                this->diagnostics.push_back(std::move(diagnostic));
                this->condition.notify_all();
            } else {
                /// @details 描述冲突（同 topic 不同编码/Schema/策略）或通道 ID 耗尽只拒绝本次
                ///          注册，会话仍可录制其他通道；只记录诊断，不置失败 latch。
                detail::Diagnostic diagnostic;
                diagnostic.code     = "channel_description_conflict";
                diagnostic.severity = "error";
                diagnostic.topic    = spec.topic;
                diagnostic.detail   = status.detail;
                diagnostic.action   = "reject_channel_registration";
                this->diagnostics.push_back(std::move(diagnostic));
            }
            return status;
        }
        this->channels.emplace(id, spec);
        return {};
    }

    /// @brief 提交前的完整校验。
    /// @details 校验顺序：会话可接收性、通道存在、载荷指针、发布时间策略、源时钟、队列
    ///          预算。停止后的提交计入 rejected（finalize 冻结后除外）；参数错误是调用方
    ///          问题，不计入源端消息统计。
    /// @pre 调用者必须持有 mutex。
    SubmitResult Recorder::Impl::check_submission(
        ChannelId                           channel,
        std::uint64_t                       size,
        bool                                payload_pointer_ok,
        const std::optional<std::uint64_t>& publish_time_ns,
        const std::optional<SourceClock>&   source_clock,
        PublishTimePolicy&                  policy
    ) {
        if (this->state != State::Running) {
            /// @details 从未成功启动是调用方错误，不计数；已启动但已停止/正在停止的提交是
            ///          源端消息被拒，计入 rejected，除非统计快照已经冻结。
            if (!this->started) {
                return {
                    SubmitError::Stopped,
                    {"submit", this->session_directory, "recorder is not started"}
                };
            }
            if (!this->counters_frozen) {
                ++this->statistics.rejected;
            }
            /// @note WriterFailed 优先于普通 Stopped，让调用方知道是会话级失败。
            if (this->writer_failed) {
                return {
                    SubmitError::WriterFailed,
                    {"submit",
                     this->session_directory,
                     "writer failed; recorder rejects new messages"}
                };
            }
            return {
                SubmitError::Stopped,
                {"submit", this->session_directory, "recorder is stopped"}
            };
        }
        const auto existing = this->channels.find(channel);
        if (existing == this->channels.end()) {
            return {
                SubmitError::InvalidArgument,
                {"submit", this->session_directory, "channel is not registered"}
            };
        }
        if (!payload_pointer_ok) {
            return {
                SubmitError::InvalidArgument,
                {"submit",
                 this->session_directory,
                 "payload pointer is required for nonempty messages"}
            };
        }
        /// @details 策略在注册时固定：SourceRequired 必须有真实发布时间；LogTimeOnly 必须没有，
        ///          写 MCAP 时用 log_time 回填；PerMessage 两者皆可。
        policy = existing->second.publish_time_policy;
        if ((policy == PublishTimePolicy::SourceRequired && !publish_time_ns) ||
            (policy == PublishTimePolicy::LogTimeOnly && publish_time_ns)) {
            return {
                SubmitError::InvalidArgument,
                {"submit",
                 this->session_directory,
                 "publish time does not match the channel policy"}
            };
        }
        if (source_clock && !detail::valid_source_clock(*source_clock)) {
            return {
                SubmitError::InvalidArgument,
                {"submit", this->session_directory, "invalid source clock description"}
            };
        }
        /// @details 检查与入队在同一把锁内，queue_bytes 不会被其他提交线程插队。单条消息
        ///          大于总预算时永远无法入队，与队列已满同样处理。
        if (size > this->options.queue_byte_limit ||
            this->queue_bytes > this->options.queue_byte_limit - size) {
            ++this->statistics.rejected;
            return {
                SubmitError::QueueFull,
                {"submit", this->session_directory, "queue byte limit exceeded"}
            };
        }
        return {};
    }

    /// @brief 复制载荷后入队。
    /// @details 持锁完成校验、拷贝、入队和计数。Item 里的 policy 是通道策略的快照，
    ///          写线程因此不必再查 channels 表。
    SubmitResult Recorder::Impl::submit_copy(ChannelId channel, const MessageView& message) {
        std::lock_guard   lock(this->mutex);
        PublishTimePolicy policy             = PublishTimePolicy::LogTimeOnly;
        const bool        payload_pointer_ok = message.data != nullptr || message.size == 0;
        auto              result             = this->check_submission(
            channel,
            message.size,
            payload_pointer_ok,
            message.publish_time_ns,
            message.source_clock,
            policy
        );
        if (!result.ok()) {
            return result;
        }

        Item item;
        item.channel         = channel;
        item.log_time_ns     = message.log_time_ns;
        item.publish_time_ns = message.publish_time_ns;
        item.sequence        = message.sequence;
        item.source_clock    = message.source_clock;
        item.policy          = policy;
        if (message.size != 0) {
            item.data.assign(message.data, message.data + message.size);
        }
        /// @details 载荷拷贝和入队都发生在记账之前：分配失败时异常沿调用栈返回，accepted 和
        ///          queue_bytes 都没有变化，统计不会虚高。
        const auto payload_bytes = static_cast<std::uint64_t>(item.data.size());
        this->queue.push_back(std::move(item));
        this->queue_bytes += payload_bytes;
        ++this->statistics.accepted;
        this->condition.notify_one();
        return {};
    }

    /// @brief 移动载荷后入队。
    /// @details 与 submit_copy 相同的校验；区别是成功入队时移动载荷，所有权随之转移。
    ///          拒绝和入队失败都不动 message，调用方可以重试，这是公开头的承诺。
    SubmitResult Recorder::Impl::submit_owned(ChannelId channel, OwnedMessage&& message) {
        std::lock_guard   lock(this->mutex);
        PublishTimePolicy policy = PublishTimePolicy::LogTimeOnly;
        auto              result = this->check_submission(
            channel,
            message.data.size(),
            true,
            message.publish_time_ns,
            message.source_clock,
            policy
        );
        if (!result.ok()) {
            /// @note 拒绝时不移动载荷，所有权仍归调用方。
            return result;
        }

        /// @details 先为队列预留槽位，再移动载荷。emplace_back 可能分配失败抛异常，此时尚未
        ///          碰过 message；其后的字段赋值都是 noexcept 移动，不会再失败。
        this->queue.emplace_back();
        Item& item           = this->queue.back();
        item.channel         = channel;
        item.log_time_ns     = message.log_time_ns;
        item.publish_time_ns = message.publish_time_ns;
        item.sequence        = message.sequence;
        item.source_clock    = std::move(message.source_clock);
        item.policy          = policy;
        item.data            = std::move(message.data);
        this->queue_bytes += item.data.size();
        ++this->statistics.accepted;
        this->condition.notify_one();
        return {};
    }
    /// @brief 请求停止并返回共享的停止结果。
    /// @details 幂等，可在任意时刻调用。未成功启动时返回现造的已就绪结果：从未启动为
    ///          NotStarted，启动失败为 StartFailure，且不修改 recorder。已启动时首次调用
    ///          把 Running 转为 Stopping 并广播；后续调用只返回同一个共享 future。
    std::shared_future<StopResult> Recorder::Impl::stop_async() {
        std::lock_guard lock(this->mutex);
        if (!this->started) {
            StopResult result;
            if (this->start_error.ok()) {
                result.reason = StopReason::NotStarted;
                result.error  = {"stop", this->session_directory, "recorder has not been started"};
            } else {
                result.reason = StopReason::StartFailure;
                result.error  = this->start_error;
            }
            return ready_future(std::move(result));
        }
        if (this->state == State::Running) {
            this->state          = State::Stopping;
            this->stop_requested = true;
            this->condition.notify_all();
        }
        return this->future;
    }

    /// @brief 在调用线程阻塞到 finalize 完成。
    /// @warning 不要在可能被写线程等待的回调里调用，否则会互相等待。
    StopResult Recorder::Impl::stop() {
        return this->stop_async().get();
    }

    Recorder::Recorder(RecorderOptions options)
        : impl_(std::make_unique<Impl>(std::move(options))) {
    }

    /// @brief 析构 Recorder。
    /// @details Impl 的析构会 stop_async 并 join 写线程，因此销毁未停止的 Recorder 可能
    ///          阻塞到最后一次写入、载荷拷贝或磁盘同步结束。
    Recorder::~Recorder() = default;

    Status Recorder::start() {
        return this->impl_->start();
    }

    /// @brief 返回会话使用的绝对父目录。
    /// @details start() 之前返回解析后的选项父目录，之后返回实际会话目录的父目录。
    ///          持锁是为了避开 start() 对 session_directory 的写入。
    std::filesystem::path Recorder::parent_directory() const {
        std::lock_guard lock(this->impl_->mutex);
        if (!this->impl_->session_directory.empty()) {
            return this->impl_->session_directory.parent_path();
        }
        std::error_code error;
        const auto      absolute =
            std::filesystem::absolute(this->impl_->options.parent_directory, error);
        return error ? this->impl_->options.parent_directory : absolute;
    }

    Status Recorder::register_channel(const ChannelSpec& spec, ChannelId& id) {
        return this->impl_->register_channel(spec, id);
    }

    SubmitResult Recorder::submit_copy(ChannelId channel, MessageView message) {
        return this->impl_->submit_copy(channel, message);
    }

    SubmitResult Recorder::submit_owned(ChannelId channel, OwnedMessage&& message) {
        return this->impl_->submit_owned(channel, std::move(message));
    }

    std::shared_future<StopResult> Recorder::stop_async() {
        return this->impl_->stop_async();
    }

    StopResult Recorder::stop() {
        return this->impl_->stop();
    }

}  // namespace robot_mcap
