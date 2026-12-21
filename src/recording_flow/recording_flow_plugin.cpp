#include <memory>
#include <stdexcept>
#include <utility>

#include "robot_mcap/recording_flow.hpp"

/// @file
/// @brief 组合层：录制流程和插件运行时唯一相遇的翻译单元。
/// @details recording_flow.cpp 不包含插件 SDK 类型，plugin_runtime.cpp 不包含录制类型。
///          插件在 apply() 接入 sink 并公开服务，在 activate() 启动录制，在 finalize()
///          停止录制——此时数据源已 stop 并 wait 完毕，核心可以安全收尾。
namespace robot_mcap {

    RecordingFlowPlugin::RecordingFlowPlugin(std::shared_ptr<RecordingFlow> flow)
        : flow_(std::move(flow)) {
    }

    /// @brief 依赖宿主绑定的 IRecordingSink；提供 IMessageSink（数据源只能注册通道和提交
    ///       消息，不能启停核心）、IPrecheckRegistry（apply 阶段追加检查）和
    ///       IRecordingStatus。数据源 require IRecordingStatus，依赖排序保证 flow 先
    ///       初始化，activate 顺序保证核心先于数据源开始生产。
    PluginDescriptor RecordingFlowPlugin::describe() const {
        PluginDescriptor descriptor;
        descriptor.id = "recording_flow";
        descriptor.
            requires
        = {require_service<IRecordingSink>("IRecordingSink")};
        descriptor.provides = {
            provide_service<IMessageSink>("IMessageSink"),
            provide_service<IPrecheckRegistry>("IPrecheckRegistry"),
            provide_service<IRecordingStatus>("IRecordingStatus"),
        };
        return descriptor;
    }

    /// @brief 只做装配：取宿主服务、附加到 flow、登记本插件提供的服务，并注册 finalize
    ///       阶段的停止动作。任何失败都抛异常，由 runtime 捕获并回滚整个启动。
    void RecordingFlowPlugin::apply(Context& context, Scope& scope) {
        if (!flow_) {
            throw std::runtime_error("recording flow is null");
        }
        auto sink = context.require<IRecordingSink>();
        /// @note attach_sink 同时校验 sink 的输出目录与预检目录一致；不一致在启动前失败。
        const Status attached = flow_->attach_sink(sink);
        if (!attached.ok()) {
            throw std::runtime_error(attached.detail);
        }
        /// @note 三个服务句柄都交给 scope 持有，release 阶段逆序撤销。IMessageSink 暴露的是
        ///       同一个 sink 对象，数据源因此直接写入核心；句柄若提前丢弃，服务立即消失，
        ///       后续提供校验会让启动失败。
        scope.own(context.provide<IMessageSink>(std::static_pointer_cast<IMessageSink>(sink)));
        scope.own(context.provide<IPrecheckRegistry>(flow_->precheck_registry()));
        scope.own(context.provide<IRecordingStatus>(flow_));
        /// @note 在 finalize 阶段停核心：runtime 的所有 stop（停止生产）和 wait（排空在途
        ///       工作）都已完成，此时停止 Recorder 才能安全完成写入；这也早于 release 和
        ///       原生模块卸载，flow 释放 sink 时插件代码仍然有效。
        ///       停止失败必须抛出，让 runtime 记录 cleanup error，而不是静默报告成功；
        ///       抛出不会阻止其余插件的 finalize 动作继续执行。
        auto flow = flow_;
        scope.on_finalize([flow]() {
            const RecordingFlowResult result = flow->stop();
            if (result.stop && !result.stop->ok()) {
                throw std::runtime_error(
                    "recording stop failed: " + result.stop->error.operation + ": " +
                    result.stop->error.detail
                );
            }
        });
    }

    /// @brief activate 阶段启动核心。预检在这里运行，此时所有插件的 apply() 已完成，
    ///       数据源配置对检查可见。
    Status RecordingFlowPlugin::activate() {
        return flow_->start();
    }

    /// @brief 创建录制流程插件的工厂。
    /// @details 工厂捕获宿主持有的 flow 并共享所有权；运行时一次性，正常只会创建一个实例。
    PluginFactory recording_flow_factory(std::shared_ptr<RecordingFlow> flow) {
        return [flow = std::move(flow)]() -> std::shared_ptr<IPlugin> {
            return std::make_shared<RecordingFlowPlugin>(flow);
        };
    }

}  // namespace robot_mcap
