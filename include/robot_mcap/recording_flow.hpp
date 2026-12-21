#pragma once

/// @file
/// @brief 录制流程编排：预检、核心启停和插件形态。
/// @details 这里是 recorder 与 plugin_runtime 唯一相遇的公共边界，数据源插件通过
///          IMessageSink、IRecordingStatus 和 IPrecheckRegistry 交互，正常装配下拿不到核心的
///          启动/停止控制。实现位于 src/recording_flow/。装配顺序见
///          docs/architecture/module-layout.md 的插件装配链。

#include <cstdint>
#include <filesystem>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include "robot_mcap/plugin_runtime.hpp"
#include "robot_mcap/recorder.hpp"

namespace robot_mcap {

    /// @brief 核心会话启动前提供给预检的输入。
    /// @details output_directory 是会话目录的父目录，必须与 attach_sink() 收到的
    ///          IRecordingSink::output_directory() 一致；required_free_bytes 为 0 表示不检查空间。
    struct StartContext {
        std::filesystem::path output_directory;         ///< 会话目录的父目录。
        std::uint64_t         required_free_bytes = 0;  ///< 要求的最小剩余空间；0 表示不检查。
    };

    /// @brief 单个预检的结果。
    /// @details name 由注册表用注册时的名字填写，run() 返回时可以留空。
    struct PrecheckResult {
        std::string name;       ///< 检查名。
        bool        ok = true;  ///< 是否通过。
        std::string detail;     ///< 失败说明。
    };

    /// @brief 单项启动前检查。
    class IPrecheck {
       public:
        virtual ~IPrecheck() = default;
        /// @brief 运行检查。
        /// @details 在全部插件 apply() 之后运行，因此 apply() 里完成的数据源发现和订阅准备已经
        ///          可见。它在 flow 的 activate 阶段、核心启动之前执行；要求 IRecordingStatus
        ///          的数据源一定在预检完成后才 activate。抛出的异常由注册表转成失败结果，不中止
        ///          其余预检。
        /// @param context 启动上下文。
        /// @return 检查结果。
        virtual PrecheckResult run(const StartContext& context) = 0;
    };

    /// @brief 实例级预检集合。
    /// @details 插件（例如 ROS 适配器）在 apply() 期间添加检查；RecordingFlow 在 start() 时
    ///          运行全部检查并关闭注册表，之后的新增会抛异常，不会被静默跳过。重名或空对象
    ///          同样抛异常。
    class IPrecheckRegistry {
       public:
        virtual ~IPrecheckRegistry() = default;
        /// @brief 添加一项检查。
        /// @details 返回的句柄撤销该检查；句柄必须交给插件 Scope 持有，否则它析构时检查会被
        ///          提前移除。
        /// @param name 检查名，用于诊断和去重。
        /// @param precheck 检查对象。
        /// @return 撤销句柄。
        /// @throws std::invalid_argument name 为空或 precheck 为空。
        /// @throws std::runtime_error 注册表已关闭或 name 重复。
        virtual RegistrationHandle add(std::string name, std::shared_ptr<IPrecheck> precheck) = 0;
        /// @brief 按注册顺序运行全部检查并关闭注册表。
        /// @param context 启动上下文。
        /// @return 返回列表包含失败的检查，异常转为失败结果。
        virtual std::vector<PrecheckResult> run_all(const StartContext& context) = 0;
    };

    /// @brief 提供给数据源的消息能力。
    /// @details 数据源可以注册通道和提交消息，但不能启动或停止核心。核心 start() 之前录制器
    ///          会拒绝注册和提交，因此这些调用只能在 activate() 之后使用。
    class IMessageSink {
       public:
        virtual ~IMessageSink() = default;

        /// @brief 注册通道。
        /// @param spec 通道描述。
        /// @param id 成功时写入通道 ID。
        /// @return 成功时为空 Status。
        virtual Status register_channel(const ChannelSpec& spec, ChannelId& id) = 0;
        /// @brief 复制载荷后提交。
        /// @param channel 已注册的通道 ID。
        /// @param message 只读消息视图。
        /// @return 提交结果。
        virtual SubmitResult submit_copy(ChannelId channel, MessageView message) = 0;
        /// @brief 移动载荷后提交。
        /// @param channel 已注册的通道 ID。
        /// @param message 右值消息。
        /// @return 提交结果。
        virtual SubmitResult submit_owned(ChannelId channel, OwnedMessage&& message) = 0;
    };

    /// @brief 保留给录制流程的控制能力。
    /// @details 宿主创建一个 Recorder 并绑定一份实现；flow 插件要求这个服务，并把它的
    ///          IMessageSink 形态提供给数据源，数据源只在核心启动后才使用。
    class IRecordingSink : public IMessageSink {
       public:
        /// @brief 启动核心。
        /// @note 失败时实现应自行清理本次启动；flow 不会在启动失败后调用 stop()。
        /// @return 成功时为空 Status。
        virtual Status start() = 0;
        /// @brief 停止核心。
        /// @return 停止结果。
        virtual StopResult stop() = 0;
        /// @brief 返回核心将要写入的父目录。
        /// @details RecordingFlow::attach_sink 校验预检目标与它一致。
        /// @return 父目录路径。
        virtual std::filesystem::path output_directory() const = 0;
    };

    /// @brief 把共享的 Recorder 适配成 IRecordingSink。
    /// @details 构造时 recorder 为空抛 std::invalid_argument；sink 与宿主共享 Recorder 的所有权，
    ///          并直接转发启动、停止和消息调用。
    class CoreRecordingSink final : public IRecordingSink {
       public:
        /// @brief 用共享的 Recorder 构造 sink。
        /// @param recorder 共享的录制器。
        /// @throws std::invalid_argument recorder 为空。
        explicit CoreRecordingSink(std::shared_ptr<Recorder> recorder);

        /// @brief 启动核心。语义见 IRecordingSink::start()。
        /// @return 成功时为空 Status。
        Status start() override;
        /// @brief 注册通道。参数与返回值见 IMessageSink::register_channel()。
        /// @param spec 通道描述。
        /// @param id 成功时写入通道 ID。
        /// @return 成功时为空 Status。
        Status register_channel(const ChannelSpec& spec, ChannelId& id) override;
        /// @brief 复制载荷后提交。参数与返回值见 IMessageSink::submit_copy()。
        /// @param channel 已注册的通道 ID。
        /// @param message 只读消息视图。
        /// @return 提交结果。
        SubmitResult submit_copy(ChannelId channel, MessageView message) override;
        /// @brief 移动载荷后提交。参数与返回值见 IMessageSink::submit_owned()。
        /// @param channel 已注册的通道 ID。
        /// @param message 右值消息。
        /// @return 提交结果。
        SubmitResult submit_owned(ChannelId channel, OwnedMessage&& message) override;
        /// @brief 停止核心。语义见 IRecordingSink::stop()。
        /// @return 停止结果。
        StopResult stop() override;
        /// @brief 返回核心父目录。语义见 IRecordingSink::output_directory()。
        /// @return 父目录路径。
        std::filesystem::path output_directory() const override;

       private:
        std::shared_ptr<Recorder> recorder_;  ///< 共享的录制器。
    };

    /// @brief 后校验状态。
    /// @details v1 未实现后校验，恒为 NotRequested；后续版本会在这里增加状态。
    enum class PostCheckState {
        NotRequested  ///< v1 恒为该值。
    };

    /// @brief 流程启动状态。
    /// @details Started 只在预检全部通过且核心 start() 成功后出现。
    enum class FlowStartState {
        NotStarted,  ///< 尚未启动。
        Started,     ///< 已启动。
        Failed       ///< 启动失败。
    };

    /// @brief 录制流程的结果快照。
    struct RecordingFlowResult {
        FlowStartState start = FlowStartState::NotStarted;  ///< 流程启动状态。
        /// @brief 启动失败（缺 sink、预检失败、核心启动失败或启动期间被要求停止）时设置，
        ///        独立于核心的 StopResult；重复调用或 stop() 之后调用直接返回错误，不写入这里。
        Status start_error;
        /// @brief 实际运行过的全部预检，含失败项。
        std::vector<PrecheckResult> prechecks;
        /// @brief 仅当核心启动过且停止流程执行过才有值。预检失败或核心 start() 失败时为空；
        ///        启动期间被 stop() 且核心已启动时，start() 收尾后会写入该值（此时 start 仍为
        ///        Failed）。
        std::optional<StopResult> stop;
        /// @brief v1 不请求后校验；后续版本会增加流水线状态。
        PostCheckState post_check = PostCheckState::NotRequested;
    };

    /// @brief 数据源可见的录制状态。
    /// @details recording() 只在核心启动成功到 stop() 开始之间为 true。两个方法都可以从任意
    ///          线程调用；start() 运行预检期间预检可以回调它们。
    class IRecordingStatus {
       public:
        virtual ~IRecordingStatus() = default;
        /// @brief 核心是否正在录制。
        /// @return 已启动且尚未停止时为 true。
        virtual bool recording() const = 0;
        /// @brief 返回结果快照。
        /// @return 结果副本。
        virtual RecordingFlowResult result() const = 0;
    };

    /// @brief 宿主持有的流程编排：预检、核心启停和后校验状态。
    /// @details 数据源插件要求 IRecordingStatus 服务，因此它们在 flow 之后初始化，并且只在
    ///          核心启动之后才 activate。
    class RecordingFlow final : public IRecordingStatus {
       public:
        /// @brief 构造流程编排。
        /// @param context 启动上下文。
        explicit RecordingFlow(StartContext context);
        ~RecordingFlow() override;
        /// @brief 流程不可拷贝。
        RecordingFlow(const RecordingFlow&) = delete;
        /// @brief 流程不可拷贝赋值。
        RecordingFlow& operator=(const RecordingFlow&) = delete;

        /// @brief 在 start() 之前绑定唯一的 sink。
        /// @details sink 为空、已绑定、流程已开始启动（含失败）或已停止都返回错误。
        ///          sink->output_directory() 与 StartContext.output_directory 不一致时拒绝绑定
        ///          （两者按绝对路径和 lexically_normal 比较）。
        /// @param sink 唯一的录制 sink。
        /// @return 成功时为空 Status；sink 为空、已绑定、流程已开始启动或已停止、目录不一致
        ///         或路径解析失败时返回错误。
        Status attach_sink(std::shared_ptr<IRecordingSink> sink);
        /// @brief 返回预检注册表。
        /// @details 与插件通过 IPrecheckRegistry 服务看到的是同一实例；它在运行预检时或
        ///          stop() 时关闭，并在 stop() 时清空条目。
        /// @return 预检注册表。
        std::shared_ptr<IPrecheckRegistry> precheck_registry() const;

        /// @brief 依次运行全部预检，再启动核心。
        /// @details 预检或核心启动失败时流程保持 Failed，之后 stop() 不会调用核心的 stop()。
        ///          同一实例只允许启动一次；重复调用或 stop() 之后调用都返回错误。
        ///          若启动过程中被 stop() 且核心已启动成功，start() 会停止核心并报告失败。
        /// @return 成功时为空 Status。
        Status start();
        /// @brief 停止核心并返回结果快照；可重复调用，后续调用返回缓存结果。
        /// @details 在 PluginRuntime 中必须由运行时的 finalize 阶段调用，确保数据源已经 stop 并
        ///          wait；只有不使用运行时的纯核心用法才由宿主直接调用。stop() 会释放 sink 引用
        ///          并清空预检注册表，避免它们的生命周期超过运行时。在 start() 之前调用不会启动
        ///          核心，但会阻止之后的 start()；在 start() 进行中调用时 stop() 不直接停核心，
        ///          由 start() 在核心启动成功后收尾；与并发 start() 交错时，start() 收尾可能
        ///          重写结果快照。
        /// @return 流程结果。
        RecordingFlowResult stop();

        /// @brief 核心已启动且尚未开始停止时为 true。
        /// @return 是否正在录制。
        bool recording() const override;
        /// @brief 返回结果快照。
        /// @details start() 运行预检期间可读取；stop() 持有互斥量停止核心，期间调用会等待
        ///          停止完成；与并发 start() 交错时，start() 收尾后可见更新后的值。
        /// @return 结果副本。
        RecordingFlowResult result() const override;
        /// @brief 只表示 start() 曾经成功；stop() 之后仍为 true。
        /// @details 判断当前是否录制用 recording()。
        /// @return start() 是否成功过。
        bool started() const;

       private:
        struct Impl;
        std::unique_ptr<Impl> impl_;  ///< 实现体。
    };

    /// @brief 内置插件，把宿主持有的 RecordingFlow 接入运行时。
    /// @details 插件 id 固定为 "recording_flow"；要求 IRecordingSink，提供 IMessageSink、
    ///          IPrecheckRegistry 和 IRecordingStatus，并把 sink 的 IMessageSink 形态转给数据源。
    ///          apply() 阶段把 flow 绑定到 sink，activate() 启动流程，finalize 阶段停止流程；
    ///          停止失败会抛异常，进入运行时的清理错误列表。
    class RecordingFlowPlugin final : public IPlugin {
       public:
        /// @brief 构造插件。
        /// @param flow 宿主持有的录制流程。
        explicit RecordingFlowPlugin(std::shared_ptr<RecordingFlow> flow);

        /// @brief 返回插件描述符。语义见 IPlugin::describe()。
        /// @return 插件描述符。
        PluginDescriptor describe() const override;
        /// @brief 装配插件。语义见 IPlugin::apply()。
        /// @param context 服务注册视图。
        /// @param scope 资源作用域。
        void apply(Context& context, Scope& scope) override;
        /// @brief 启动流程。语义见 IPlugin::activate()。
        /// @return 成功时为空 Status。
        Status activate() override;

       private:
        std::shared_ptr<RecordingFlow> flow_;  ///< 宿主持有的录制流程。
    };

    /// @brief 返回捕获同一个 flow 实例的工厂。
    /// @details 每次调用创建一个共享该 flow 的插件。
    /// @param flow 宿主持有的录制流程。
    /// @return 插件工厂。
    PluginFactory recording_flow_factory(std::shared_ptr<RecordingFlow> flow);

}  // namespace robot_mcap
