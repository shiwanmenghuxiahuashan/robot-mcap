#include "robot_mcap/recording_flow.hpp"

#include <atomic>
#include <mutex>
#include <stdexcept>
#include <string>
#include <system_error>
#include <utility>
#include <vector>

#include "recording_flow/prechecks.hpp"

/// @file
/// @brief RecordingFlow 的实现：预检、核心启动/停止和状态快照。
/// @details 宿主创建 flow，通常经 RecordingFlowPlugin 接入 PluginRuntime，由运行时按
///          apply -> activate -> finalize 驱动。核心一侧只通过 IRecordingSink 交互，
///          本文件不含插件装配代码；插件接入在 recording_flow_plugin.cpp。

namespace robot_mcap {

    /// @brief 控制路径共享状态。
    /// @details mutex 保护除 recording 外的字段；recording 用原子量，因为数据源在提交热路径
    ///          上查询它。starting 表示 start() 已释放锁、正在跑预检和 sink->start()；此时
    ///          stop() 不直接停核心，只置位 stopped，由 start() 在核心启动成功后收尾。
    struct RecordingFlow::Impl {
        StartContext                              context;                ///< 启动上下文。
        std::shared_ptr<IRecordingSink>           sink;                   ///< 唯一的录制 sink。
        std::shared_ptr<detail::PrecheckRegistry> prechecks;              ///< 预检注册表。
        std::vector<RegistrationHandle>           base_precheck_handles;  ///< 释放即撤销内置检查。
        mutable std::mutex                        mutex;  ///< 保护除 recording 外的字段。
        FlowStartState      start_state = FlowStartState::NotStarted;  ///< 流程启动状态。
        bool                starting    = false;  ///< start() 正在锁外执行预检和 sink->start()。
        bool                stopped     = false;  ///< stop() 已调用；粘性，启动线程据此自停。
        std::atomic<bool>   recording{false};     ///< 无锁状态位，数据源在提交路径上查询。
        RecordingFlowResult result;               ///< 结果快照。
    };

    RecordingFlow::RecordingFlow(StartContext context) : impl_(std::make_unique<Impl>()) {
        /// @note 内置检查在这里注册；句柄保存在 Impl 中，句柄失效意味着检查被撤销。
        impl_->context               = std::move(context);
        impl_->prechecks             = std::make_shared<detail::PrecheckRegistry>();
        impl_->base_precheck_handles = detail::add_base_prechecks(*impl_->prechecks);
    }

    RecordingFlow::~RecordingFlow() = default;

    /// @brief 附加唯一的录制 sink，必须在 start() 之前。sink 的 output_directory() 是
    ///       Recorder 创建会话目录的父目录，必须与预检使用的 context.output_directory 一致。
    Status RecordingFlow::attach_sink(std::shared_ptr<IRecordingSink> sink) {
        if (!sink) {
            return {"flow_attach", {}, "recording sink is required"};
        }
        std::lock_guard lock(impl_->mutex);
        if (impl_->sink) {
            return {"flow_attach", {}, "recording sink is already attached"};
        }
        if (impl_->start_state != FlowStartState::NotStarted || impl_->starting || impl_->stopped) {
            return {"flow_attach", {}, "flow has already started or stopped"};
        }
        /// @note 预检探测的是 StartContext.output_directory，核心实际写入的是
        ///       sink->output_directory()（Recorder 的父目录）。两者不一致时预检会检查
        ///       另一个卷，所以启动前直接拒绝。比较使用 absolute() 加词法规范化，不解析
        ///       符号链接；等价目录经符号链接表达时会被保守拒绝。
        try {
            const auto sink_directory =
                std::filesystem::absolute(sink->output_directory()).lexically_normal();
            const auto flow_directory =
                std::filesystem::absolute(impl_->context.output_directory).lexically_normal();
            if (sink_directory != flow_directory) {
                return {
                    "flow_attach",
                    {},
                    "precheck output directory does not match the recording sink"
                };
            }
        } catch (const std::exception& exception) {
            /// @note absolute()/lexically_normal() 在非法路径上抛异常，转成 Status 返回。
            return {
                "flow_attach",
                {},
                std::string("cannot resolve output directories: ") + exception.what()
            };
        }
        impl_->sink = std::move(sink);
        return {};
    }

    /// @brief 返回与插件共享的注册表指针。开始运行预检或 stop() 会关闭注册表；关闭后
    ///       add() 抛异常，但已取得的指针可以安全保留。
    std::shared_ptr<IPrecheckRegistry> RecordingFlow::precheck_registry() const {
        return impl_->prechecks;
    }

    /// @brief 启动顺序固定为：预检 -> 核心 start()。一次性入口，预检或核心启动失败后保持
    ///       Failed。耗时操作（插件预检、核心启动）在锁外进行，见 Impl 的 starting 说明。
    /// @return 成功时为空 Status；重复启动、已停止、缺 sink、预检或核心启动失败时返回错误。
    Status RecordingFlow::start() {
        std::shared_ptr<IRecordingSink>           sink;
        std::shared_ptr<detail::PrecheckRegistry> prechecks;
        StartContext                              context;
        {
            /// @note 复制本轮需要的状态后立刻释放锁；预检可能回调 result()/recording()，
            ///       持锁运行会自锁。
            std::lock_guard lock(impl_->mutex);
            if (impl_->start_state != FlowStartState::NotStarted || impl_->starting ||
                impl_->stopped) {
                return {"flow_start", {}, "flow has already started or stopped"};
            }
            /// @note 没有 sink 就无法启动核心。失败写入 result 并转为终态，调用方之后
            ///       从 result() 也能看到原因，start() 不会重试。
            if (!impl_->sink) {
                impl_->start_state        = FlowStartState::Failed;
                impl_->result.start       = FlowStartState::Failed;
                impl_->result.start_error = {"flow_start", {}, "recording sink is not attached"};
                return impl_->result.start_error;
            }
            impl_->starting = true;
            sink            = impl_->sink;
            prechecks       = impl_->prechecks;
            context         = impl_->context;
        }

        /// @note 预检和 sink.start() 都不持 flow 锁：预检是插件扩展点，可能回调
        ///       IRecordingStatus::result()/recording()，持锁运行会死锁。
        std::vector<PrecheckResult> results;
        Status                      error;
        /// @note 预检必须先于核心启动：插件在 apply() 阶段完成数据源配置，预检能看到这些
        ///       状态；核心一旦启动就开始接受提交，检查只能在此之前做。
        ///       run_all 在开始执行前就关闭注册表，因此运行期间新的 add() 也会失败。
        try {
            results = prechecks->run_all(context);
        } catch (const std::exception& exception) {
            error = {"precheck", {}, exception.what()};
        } catch (...) {
            error = {"precheck", {}, "unknown precheck error"};
        }
        /// @note run_all 已把单项检查的异常转成失败结果；这里取第一个失败作为 start_error，
        ///       完整结果列表留在 result.prechecks，便于一次报告多个问题。
        if (error.ok()) {
            for (const auto& result : results) {
                if (!result.ok) {
                    error = {"precheck", {}, result.name + ": " + result.detail};
                    break;
                }
            }
        }
        /// @note 预检全部通过才启动核心。失败时不调用 sink->stop()：IRecordingSink::start()
        ///       的契约是失败时自行清理，CoreRecordingSink 由 Recorder 保证这一点。
        if (error.ok()) {
            try {
                error = sink->start();
            } catch (const std::exception& exception) {
                error = {"flow_start", {}, exception.what()};
            } catch (...) {
                error = {"flow_start", {}, "unknown sink start error"};
            }
        }

        /// @note 回到锁内一次性提交状态。启动期间 stop() 可能已置位 stopped 并直接返回，
        ///       此时 start_state 还不是 Started，停核心的责任落在启动线程身上。
        bool stopped_during_start = false;
        {
            std::lock_guard lock(impl_->mutex);
            impl_->starting         = false;
            impl_->result.prechecks = std::move(results);
            if (!error.ok()) {
                impl_->start_state        = FlowStartState::Failed;
                impl_->result.start       = FlowStartState::Failed;
                impl_->result.start_error = error;
            } else if (impl_->stopped) {
                stopped_during_start      = true;
                impl_->start_state        = FlowStartState::Failed;
                impl_->result.start       = FlowStartState::Failed;
                impl_->result.start_error = {"flow_start", {}, "flow was stopped while starting"};
                error                     = impl_->result.start_error;
            } else {
                impl_->start_state  = FlowStartState::Started;
                impl_->result.start = FlowStartState::Started;
                impl_->recording.store(true);
            }
        }
        /// @note 启动成功但期间被要求停止：在锁外完成停止，避免长时间阻塞 result()/recording()，
        ///       然后把 StopResult 写回结果。核心可能已经写入部分数据，结果保留 stop 的真实状态。
        if (stopped_during_start) {
            StopResult stopped_core;
            try {
                stopped_core = sink->stop();
            } catch (const std::exception& exception) {
                stopped_core.error = {"flow_stop", {}, exception.what()};
            } catch (...) {
                stopped_core.error = {"flow_stop", {}, "unknown stop error"};
            }
            std::lock_guard lock(impl_->mutex);
            impl_->result.stop = stopped_core;
        }
        return error;
    }

    /// @brief 幂等停止：首次调用设置粘性 stopped 并返回当前结果快照，顺序调用后续返回缓存。
    ///       stopped 在停止核心之前置位，使并发的 start() 能观察到“启动期间已要求停止”；
    ///       与并发 start() 交错时，start() 收尾会更新结果快照。
    /// @return 结果快照。
    RecordingFlowResult RecordingFlow::stop() {
        std::lock_guard lock(impl_->mutex);
        if (impl_->stopped) {
            return impl_->result;
        }
        impl_->stopped = true;
        /// @note 先翻转 recording 再停核心：数据源据此停止提交，核心随后只需排空已有队列。
        impl_->recording.store(false);
        /// @note 只有核心确实启动过才停止它。未启动、启动失败或仍在启动时不在这里停止：
        ///       未启动/失败没有可停的核心，启动中的核心由 start() 收尾，避免对从未 start()
        ///       过的 sink 调用 stop()。
        if (impl_->start_state == FlowStartState::Started) {
            try {
                impl_->result.stop = impl_->sink->stop();
            } catch (const std::exception& exception) {
                StopResult failed;
                failed.error       = {"flow_stop", {}, exception.what()};
                impl_->result.stop = failed;
            } catch (...) {
                StopResult failed;
                failed.error       = {"flow_stop", {}, "unknown stop error"};
                impl_->result.stop = failed;
            }
        }
        /// @note v1 不请求后校验；后续版本会在这里接入管线状态。
        impl_->result.post_check = PostCheckState::NotRequested;
        /// @note 在返回前释放 sink 和插件预检，并且此时原生模块仍然加载：flow 归宿主所有，
        ///       可能比 PluginRuntime 活得久；若拖到 Impl 析构才释放，析构会调用已卸载模块
        ///       中的代码。runtime 的调用点在 finalize 阶段，早于 release 和模块卸载。
        ///       prechecks->clear() 同时关闭注册表，此后 add() 抛异常。
        impl_->sink.reset();
        impl_->prechecks->clear();
        return impl_->result;
    }

    /// @brief 无锁查询，供数据源在提交热路径上调用。false 只表示不再接受新提交，
    ///       不代表核心已经排空或写入完成。
    /// @return 当前是否正在录制。
    bool RecordingFlow::recording() const {
        return impl_->recording.load();
    }

    /// @brief 返回结果副本。核心停止期间 stop() 持有 mutex，这里的查询会等待停止完成。
    /// @return 结果副本。
    RecordingFlowResult RecordingFlow::result() const {
        std::lock_guard lock(impl_->mutex);
        return impl_->result;
    }

    /// @brief 只表示 start() 曾经成功；stop() 之后仍为 true。判断当前是否仍在录制用
    ///       recording()。
    /// @return start() 是否成功过。
    bool RecordingFlow::started() const {
        std::lock_guard lock(impl_->mutex);
        return impl_->start_state == FlowStartState::Started;
    }

    /// @brief 包装宿主拥有的 Recorder。null 检查放在构造期，转发方法于是不需要重复判断。
    /// @param recorder 共享的录制器。
    /// @throws std::invalid_argument recorder 为空。
    CoreRecordingSink::CoreRecordingSink(std::shared_ptr<Recorder> recorder)
        : recorder_(std::move(recorder)) {
        if (!recorder_) {
            throw std::invalid_argument("recorder is required");
        }
    }

    /// @brief 以下方法直接转发到 Recorder 的线程安全接口，本类不增加同步或状态。
    /// @return 见对应的 Recorder 接口。
    Status CoreRecordingSink::start() {
        return recorder_->start();
    }

    Status CoreRecordingSink::register_channel(const ChannelSpec& spec, ChannelId& id) {
        return recorder_->register_channel(spec, id);
    }

    SubmitResult CoreRecordingSink::submit_copy(ChannelId channel, MessageView message) {
        return recorder_->submit_copy(channel, message);
    }

    SubmitResult CoreRecordingSink::submit_owned(ChannelId channel, OwnedMessage&& message) {
        return recorder_->submit_owned(channel, std::move(message));
    }

    StopResult CoreRecordingSink::stop() {
        return recorder_->stop();
    }

    /// @brief 返回 Recorder 的父目录：会话目录由 Recorder 在其下按 session_id 创建。
    /// @return 父目录路径。
    std::filesystem::path CoreRecordingSink::output_directory() const {
        return recorder_->parent_directory();
    }

}  // namespace robot_mcap
