#include "robot_mcap/recording_flow.hpp"

#include <memory>
#include <stdexcept>
#include <utility>

namespace robot_mcap {

// 组合层。这里是录制流程和插件运行时唯一相遇的翻译单元：
// recording_flow.cpp 不包含插件 SDK 类型，plugin_runtime.cpp 不包含录制类型。

RecordingFlowPlugin::RecordingFlowPlugin(std::shared_ptr<RecordingFlow> flow)
    : flow_(std::move(flow)) {}

PluginDescriptor RecordingFlowPlugin::describe() const {
  PluginDescriptor descriptor;
  descriptor.id = "recording_flow";
  descriptor.requires = {require_service<IRecordingSink>("IRecordingSink")};
  descriptor.provides = {
      provide_service<IMessageSink>("IMessageSink"),
      provide_service<IPrecheckRegistry>("IPrecheckRegistry"),
      provide_service<IRecordingStatus>("IRecordingStatus"),
  };
  return descriptor;
}

void RecordingFlowPlugin::apply(Context& context, Scope& scope) {
  if (!flow_) {
    throw std::runtime_error("recording flow is null");
  }
  auto sink = context.require<IRecordingSink>();
  const Status attached = flow_->attach_sink(sink);
  if (!attached.ok()) {
    throw std::runtime_error(attached.detail);
  }
  scope.own(context.provide<IMessageSink>(std::static_pointer_cast<IMessageSink>(sink)));
  scope.own(context.provide<IPrecheckRegistry>(flow_->precheck_registry()));
  scope.own(context.provide<IRecordingStatus>(flow_));
  auto flow = flow_;
  scope.on_finalize([flow]() {
    const RecordingFlowResult result = flow->stop();
    if (result.stop && !result.stop->ok()) {
      throw std::runtime_error("recording stop failed: " +
                               result.stop->error.operation + ": " +
                               result.stop->error.detail);
    }
  });
}

Status RecordingFlowPlugin::activate() { return flow_->start(); }

PluginFactory recording_flow_factory(std::shared_ptr<RecordingFlow> flow) {
  return [flow = std::move(flow)]() -> std::shared_ptr<IPlugin> {
    return std::make_shared<RecordingFlowPlugin>(flow);
  };
}

}  // namespace robot_mcap
