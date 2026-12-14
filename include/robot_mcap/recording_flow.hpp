#pragma once

// 录制流程编排：预检、核心启停和插件形态。这里是 recorder 与 plugin_runtime
// 唯一相遇的公共边界，数据源插件只看到 IMessageSink 和 IRecordingStatus，
// 拿不到核心的启动/停止控制。实现位于 src/recording_flow/。
// 装配顺序见 docs/architecture/module-layout.md 的插件装配链。

#include <cstdint>
#include <filesystem>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include "robot_mcap/plugin_runtime.hpp"
#include "robot_mcap/recorder.hpp"

namespace robot_mcap {

    // 核心会话启动前提供给预检的输入。output_directory 必须与 attach_sink() 收到的
    // IRecordingSink::output_directory() 一致；required_free_bytes 为 0 表示不检查空间。
    struct StartContext {
        std::filesystem::path output_directory;
        std::uint64_t         required_free_bytes = 0;
    };

    // 单个预检的结果。name 由注册表用注册时的名字填写，run() 返回时可以留空。
    struct PrecheckResult {
        std::string name;
        bool        ok = true;
        std::string detail;
    };

    class IPrecheck {
       public:
        virtual ~IPrecheck() = default;
        // 在全部插件 apply() 之后运行，因此 apply() 里完成的数据源发现和订阅准备已经可见。
        // 它在 flow 的 activate 阶段、核心启动之前执行；要求 IRecordingStatus 的数据源
        // 一定在预检完成后才 activate。抛出的异常由注册表转成失败结果，不中止其余预检。
        virtual PrecheckResult run(const StartContext& context) = 0;
    };

    // 实例级预检集合。插件（例如 ROS 适配器）在 apply() 期间添加检查；RecordingFlow
    // 在 start() 时运行全部检查并关闭注册表，之后的新增会抛异常，不会被静默跳过。
    // 重名或空对象同样抛异常。
    class IPrecheckRegistry {
       public:
        virtual ~IPrecheckRegistry() = default;
        // 返回的句柄撤销该检查；句柄必须交给插件 Scope 持有，否则它析构时检查会被提前移除。
        virtual RegistrationHandle add(std::string name, std::shared_ptr<IPrecheck> precheck) = 0;
        // 按注册顺序运行全部检查并关闭注册表；返回列表包含失败的检查，异常转为失败结果。
        virtual std::vector<PrecheckResult> run_all(const StartContext& context) = 0;
    };

    // 提供给数据源的消息能力。数据源可以注册通道和提交消息，但不能启动或停止核心。
    // 核心 start() 之前录制器会拒绝注册和提交，因此这些调用只能在 activate() 之后使用。
    class IMessageSink {
       public:
        virtual ~IMessageSink() = default;

        virtual Status       register_channel(const ChannelSpec& spec, ChannelId& id) = 0;
        virtual SubmitResult submit_copy(ChannelId channel, MessageView message)      = 0;
        virtual SubmitResult submit_owned(ChannelId channel, OwnedMessage&& message)  = 0;
    };

    // 保留给录制流程的控制能力。宿主创建一个 Recorder 并绑定一份实现；flow 插件要求
    // 这个服务，并把它的 IMessageSink 形态提供给数据源，数据源只在核心启动后才使用。
    class IRecordingSink : public IMessageSink {
       public:
        virtual Status     start() = 0;
        virtual StopResult stop()  = 0;
        // 核心将要写入的父目录。RecordingFlow::attach_sink 校验预检目标与它一致。
        virtual std::filesystem::path output_directory() const = 0;
    };

    // 把共享的 Recorder 适配成 IRecordingSink。构造时 recorder 为空抛 std::invalid_argument；
    // sink 与宿主共享 Recorder 的所有权，并直接转发启动、停止和消息调用。
    class CoreRecordingSink final : public IRecordingSink {
       public:
        explicit CoreRecordingSink(std::shared_ptr<Recorder> recorder);

        Status                start() override;
        Status                register_channel(const ChannelSpec& spec, ChannelId& id) override;
        SubmitResult          submit_copy(ChannelId channel, MessageView message) override;
        SubmitResult          submit_owned(ChannelId channel, OwnedMessage&& message) override;
        StopResult            stop() override;
        std::filesystem::path output_directory() const override;

       private:
        std::shared_ptr<Recorder> recorder_;
    };

    // 后校验状态。v1 未实现后校验，恒为 NotRequested；后续版本会在这里增加状态。
    enum class PostCheckState { NotRequested };

    // 流程启动状态。Started 只在预检全部通过且核心 start() 成功后出现。
    enum class FlowStartState { NotStarted, Started, Failed };

    struct RecordingFlowResult {
        FlowStartState start = FlowStartState::NotStarted;
        // start() 失败时设置，独立于核心的 StopResult。
        Status start_error;
        // 实际运行过的全部预检，含失败项。
        std::vector<PrecheckResult> prechecks;
        // 仅当核心启动过且 stop() 执行过才有值；预检或核心启动失败时为空。
        std::optional<StopResult> stop;
        // v1 不请求后校验；后续任务会增加流水线状态。
        PostCheckState post_check = PostCheckState::NotRequested;
    };

    // 数据源可见的录制状态。recording() 只在核心启动成功到 stop() 开始之间为 true。
    // 两个方法都可以从任意线程调用；start() 运行预检期间预检可以回调它们。
    class IRecordingStatus {
       public:
        virtual ~IRecordingStatus()                   = default;
        virtual bool                recording() const = 0;
        virtual RecordingFlowResult result() const    = 0;
    };

    // 宿主持有的流程编排：预检、核心启停和后校验状态。
    // 数据源插件要求 IRecordingStatus 服务，因此它们在 flow 之后初始化，
    // 并且只在核心启动之后才 activate。
    class RecordingFlow final : public IRecordingStatus {
       public:
        explicit RecordingFlow(StartContext context);
        ~RecordingFlow() override;
        RecordingFlow(const RecordingFlow&)            = delete;
        RecordingFlow& operator=(const RecordingFlow&) = delete;

        // 在 start() 之前绑定唯一的 sink。已绑定、已启动或已停止都返回错误。
        // sink->output_directory() 与 StartContext.output_directory 不一致时拒绝绑定
        // （两者按绝对路径和 lexically_normal 比较）。
        Status attach_sink(std::shared_ptr<IRecordingSink> sink);
        // 与插件通过 IPrecheckRegistry 服务看到的是同一实例；它在 start() 运行预检时
        // 关闭，在 stop() 时清空。
        std::shared_ptr<IPrecheckRegistry> precheck_registry() const;

        // 依次运行全部预检，再启动核心。预检或核心启动失败时流程保持 Failed，
        // 之后 stop() 不会调用核心的 stop()。同一实例只允许启动一次。
        // 若启动过程中被 stop()，核心会被立即停止并报告失败。
        Status start();
        // 停止核心并返回缓存结果；可重复调用，后续调用返回同一结果。
        // 在 PluginRuntime 中必须由运行时的 finalize 阶段调用，确保数据源已经 stop 并 wait；
        // 只有不使用运行时的纯核心用法才由宿主直接调用。
        // stop() 会释放 sink 和插件注册的预检，避免它们的生命周期超过运行时。
        RecordingFlowResult stop();

        // 核心已启动且尚未开始停止时为 true。
        bool recording() const override;
        // 返回结果快照，可在 start/stop 进行中读取。
        RecordingFlowResult result() const override;
        // 只表示 start() 曾经成功；stop() 之后仍为 true。判断当前是否录制用 recording()。
        bool started() const;

       private:
        struct Impl;
        std::unique_ptr<Impl> impl_;
    };

    // 内置插件，把宿主持有的 RecordingFlow 接入运行时。插件 id 固定为 "recording_flow"；
    // 要求 IRecordingSink，提供 IPrecheckRegistry 和 IRecordingStatus，并把 sink 的
    // IMessageSink 形态转给数据源。apply() 阶段把 flow 绑定到 sink，activate() 启动流程，
    // finalize 阶段停止流程；停止失败会抛异常，进入运行时的清理错误列表。
    class RecordingFlowPlugin final : public IPlugin {
       public:
        explicit RecordingFlowPlugin(std::shared_ptr<RecordingFlow> flow);

        PluginDescriptor describe() const override;
        void             apply(Context& context, Scope& scope) override;
        Status           activate() override;

       private:
        std::shared_ptr<RecordingFlow> flow_;
    };

    // 返回捕获同一个 flow 实例的工厂；每次调用创建一个共享该 flow 的插件。
    PluginFactory recording_flow_factory(std::shared_ptr<RecordingFlow> flow);

}  // namespace robot_mcap
