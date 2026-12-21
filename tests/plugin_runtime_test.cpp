/// @file
/// @brief PluginRuntime、RecordingFlow 与 RecordingFlowPlugin 的集成测试。
/// @details main() 按固定顺序调用各 test_* 函数，没有测试框架；首个 CHECK 失败即抛出并终止进程。
///          EventLog + check_order 断言关键事件的相对顺序（子序列匹配，允许其他事件穿插）。
///          FakeSink 截断真实录制，少量用例用真实 Recorder 验证 MCAP 落盘。
///          每个用例独占 test_root 下的一个子目录。

#include "robot_mcap/plugin_runtime.hpp"

#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <functional>
#include <initializer_list>
#include <iostream>
#include <limits>
#include <mcap/reader.hpp>
#include <memory>
#include <mutex>
#include <stdexcept>
#include <string>
#include <string_view>
#include <thread>
#include <utility>
#include <vector>

#include "plugin_test_support.hpp"
#include "robot_mcap/recording_flow.hpp"

namespace {

    using robot_mcap::ChannelId;
    using robot_mcap::ChannelSpec;
    using robot_mcap::Context;
    using robot_mcap::IPlugin;
    using robot_mcap::IRecordingSink;
    using robot_mcap::MessageView;
    using robot_mcap::OwnedMessage;
    using robot_mcap::PluginDescriptor;
    using robot_mcap::PluginFactory;
    using robot_mcap::PluginRuntime;
    using robot_mcap::RecordingFlow;
    using robot_mcap::RecordingFlowPlugin;
    using robot_mcap::RecordingFlowResult;
    using robot_mcap::RuntimeState;
    using robot_mcap::RuntimeStopResult;
    using robot_mcap::Scope;
    using robot_mcap::ServiceProvision;
    using robot_mcap::ServiceRequirement;
    using robot_mcap::StartContext;
    using robot_mcap::Status;
    using robot_mcap::StopResult;
    using robot_mcap::SubmitResult;

/// @note 断言失败直接抛异常，由 main() 统一捕获并返回 1；失败信息带 file:line 和表达式。
#define CHECK(condition)                                                 \
    do {                                                                 \
        if (!(condition)) {                                              \
            throw std::runtime_error(                                    \
                std::string(__FILE__) + ":" + std::to_string(__LINE__) + \
                ": check failed: " #condition                            \
            );                                                           \
        }                                                                \
    } while (false)

    /// @note 把失败的 Status 转成异常，保留 operation、path 和 detail，便于定位失败阶段。
    void check_ok(const Status& status) {
        if (!status.ok()) {
            throw std::runtime_error(
                status.operation + " " + status.path.string() + ": " + status.detail
            );
        }
    }

/// @brief 断言 Status 成功。
#define CHECK_OK(expression) check_ok(expression)

    /// @details 插件回调记录的事件日志。插件可能在自有线程回调，因此读写都加锁；
    ///          events() 返回快照，断言期间不会被并发追加打乱。
    class EventLog {
       public:
        void add(std::string event) {
            std::lock_guard lock(mutex_);
            events_.push_back(std::move(event));
        }

        std::vector<std::string> events() const {
            std::lock_guard lock(mutex_);
            return events_;
        }

       private:
        mutable std::mutex       mutex_;
        std::vector<std::string> events_;
    };

    /// @brief 断言 expected 是事件日志的子序列：按顺序找到每个事件，允许中间穿插其他事件。
    /// @details 因此它锁定的是 apply/activate/四阶段关闭的相对顺序，而非完整事件流；
    ///          失败时打印缺失的事件和实际日志。
    void check_order(const EventLog& log, std::initializer_list<std::string_view> expected) {
        const auto  events   = log.events();
        std::size_t position = 0;
        for (const auto needle : expected) {
            bool found = false;
            for (; position < events.size(); ++position) {
                if (events[position] == needle) {
                    found = true;
                    ++position;
                    break;
                }
            }
            if (!found) {
                std::string seen;
                for (const auto& event : events) {
                    seen += event + " ";
                }
                throw std::runtime_error(
                    "missing event order: " + std::string(needle) + " in [" + seen + "]"
                );
            }
        }
    }

    /// @details 两个互不相关的空接口，只用来制造插件间和插件对宿主的依赖边。
    ///          服务 identity 是 typeid(T).name()，所以必须用不同类型来代表不同服务。
    class ITestServiceA {
       public:
        virtual ~ITestServiceA() = default;
    };

    class ITestServiceB {
       public:
        virtual ~ITestServiceB() = default;
    };

    class TestServiceA final : public ITestServiceA {};
    class TestServiceB final : public ITestServiceB {};

    /// @details 由宿主直接绑定的服务，value 用来断言插件拿到的是本实例注入的对象，
    ///          而不是另一个 runtime 或另一个测试里的实例。
    class IHostService {
       public:
        virtual ~IHostService()   = default;
        virtual int value() const = 0;
    };

    class HostService final : public IHostService {
       public:
        explicit HostService(int value) : value_(value) {
        }
        int value() const override {
            return value_;
        }

       private:
        int value_;
    };

    PluginDescriptor make_descriptor(std::string id) {
        PluginDescriptor descriptor;
        descriptor.id = std::move(id);
        return descriptor;
    }

    /// @details 测试插件外壳：apply/activate 行为由用例传入的 lambda 决定，只写该用例关心的钩子。
    ///          描述符里的 id 必须与工厂注册名一致，运行时在 start() 时校验 describe().id。
    class TestPlugin final : public IPlugin {
       public:
        using Apply = std::function<void(Context&, Scope&)>;

        TestPlugin(PluginDescriptor descriptor, Apply apply, std::function<Status()> activate)
            : descriptor_(std::move(descriptor)),
              apply_(std::move(apply)),
              activate_(std::move(activate)) {
        }

        PluginDescriptor describe() const override {
            return descriptor_;
        }
        void apply(Context& context, Scope& scope) override {
            if (apply_) {
                apply_(context, scope);
            }
        }
        Status activate() override {
            return activate_ ? activate_() : Status{};
        }

       private:
        PluginDescriptor        descriptor_;
        Apply                   apply_;
        std::function<Status()> activate_;
    };

    /// @note 工厂捕获描述符与回调，每次被调用都新建一个 TestPlugin；跨用例状态由 lambda 引用捕获。
    void add_plugin(
        PluginRuntime&          runtime,
        PluginDescriptor        descriptor,
        TestPlugin::Apply       apply    = {},
        std::function<Status()> activate = {}
    ) {
        const std::string id = descriptor.id;
        check_ok(runtime.add_plugin_factory(
            id,
            [descriptor = std::move(descriptor),
             apply      = std::move(apply),
             activate   = std::move(activate)]() -> std::shared_ptr<IPlugin> {
                return std::make_shared<TestPlugin>(descriptor, apply, activate);
            }
        ));
    }

    /// @details IRecordingSink 的测试替身：不写任何数据，只记录 start/stop 次数并返回可注入的结果。
    ///          用来隔离 RecordingFlow 的编排逻辑。fail_start
    ///          模拟核心打开会话失败（目录占用、磁盘错误）， stop_result
    ///          模拟核心收尾失败（写盘或同步失败）。
    class FakeSink final : public IRecordingSink {
       public:
        FakeSink(EventLog& log, std::filesystem::path output_directory)
            : log_(log), output_directory_(std::move(output_directory)) {
        }

        Status start() override {
            ++start_calls;
            log_.add("sink.start");
            if (fail_start) {
                return {"sink_start", {}, "injected start failure"};
            }
            return {};
        }

        Status register_channel(const ChannelSpec&, ChannelId& id) override {
            id = 1;  // 流程测试不检查通道细节；返回固定 id，让测试插件还能继续提交。
            return {};
        }

        SubmitResult submit_copy(ChannelId, MessageView) override {
            return {};
        }
        SubmitResult submit_owned(ChannelId, OwnedMessage&&) override {
            return {};
        }

        StopResult stop() override {
            ++stop_calls;
            log_.add("sink.stop");
            return stop_result;
        }

        std::filesystem::path output_directory() const override {
            return output_directory_;
        }

        int        start_calls = 0;
        int        stop_calls  = 0;
        bool       fail_start  = false;
        StopResult stop_result;

       private:
        EventLog&             log_;
        std::filesystem::path output_directory_;
    };

    /// @details 原生测试模块通过宿主绑定的 IProbe 把事件写回 EventLog，使其与宿主插件的事件
    ///          落在同一条时间线上。两边必须使用同一份头文件和工具链，服务 identity 才一致。
    class Probe final : public robot_mcap_test::IProbe {
       public:
        explicit Probe(EventLog& log) : log_(log) {
        }
        void record(const std::string& event) override {
            log_.add(event);
        }

       private:
        EventLog& log_;
    };

    /// @note 每个用例独占 root 下的一个子目录；先删再建，重复运行不受上一次产物影响。
    std::filesystem::path test_directory(const std::filesystem::path& root, std::string_view name) {
        const auto      directory = root / std::string(name);
        std::error_code error;
        std::filesystem::remove_all(directory, error);
        std::filesystem::create_directories(directory);
        return directory;
    }

    /// @brief 核心顺序用例：三插件依赖图加一个宿主服务。
    /// @details provider_a 提供 ITestServiceA，consumer_b 依赖它；host_consumer_c 依赖宿主绑定的
    ///          IHostService。
    ///          选择顺序故意把消费者排在提供者前面，断言解析器按依赖重排，平局时保持选择顺序。
    ///          关闭阶段断言运行时级四阶段屏障：按初始化逆序先全部 stop，再全部 wait，再全部
    ///          finalize， 最后全部 cleanup，而不是单个插件 stop 后立刻回收；结尾的第二次 stop
    ///          断言关闭幂等。
    void test_graph_and_shutdown_order(const std::filesystem::path& root) {
        (void)test_directory(root, "graph");
        EventLog      log;
        PluginRuntime runtime;

        auto provider     = make_descriptor("provider_a");
        provider.provides = {robot_mcap::provide_service<ITestServiceA>("ITestServiceA")};
        add_plugin(
            runtime,
            provider,
            [&log](Context& context, Scope& scope) {
                log.add("provider.apply");
                scope.on_stop([&log] { log.add("provider.stop"); });
                scope.on_wait([&log] { log.add("provider.wait"); });
                scope.on_finalize([&log] { log.add("provider.finalize"); });
                scope.on_cleanup([&log] { log.add("provider.cleanup"); });
                scope.own(context.provide<ITestServiceA>(std::make_shared<TestServiceA>()));
            },
            [&log] {
                log.add("provider.activate");
                return Status{};
            }
        );

        auto consumer = make_descriptor("consumer_b");
        consumer.
            requires
        = {robot_mcap::require_service<ITestServiceA>("ITestServiceA")};
        add_plugin(
            runtime,
            consumer,
            [&log](Context& context, Scope& scope) {
                log.add("consumer.apply");
                const auto service = context.require<ITestServiceA>();
                CHECK(service != nullptr);
                scope.on_stop([&log] { log.add("consumer.stop"); });
                scope.on_wait([&log] { log.add("consumer.wait"); });
                scope.on_finalize([&log] { log.add("consumer.finalize"); });
                scope.on_cleanup([&log] { log.add("consumer.cleanup"); });
            },
            [&log] {
                log.add("consumer.activate");
                return Status{};
            }
        );

        auto host_consumer = make_descriptor("host_consumer_c");
        host_consumer.
            requires
        = {robot_mcap::require_service<IHostService>("IHostService")};
        add_plugin(
            runtime,
            host_consumer,
            [&log](Context& context, Scope& scope) {
                const auto service = context.require<IHostService>();
                log.add("host.apply=" + std::to_string(service->value()));
                scope.on_stop([&log] { log.add("host.stop"); });
                scope.on_wait([&log] { log.add("host.wait"); });
                scope.on_finalize([&log] { log.add("host.finalize"); });
                scope.on_cleanup([&log] { log.add("host.cleanup"); });
            },
            [&log] {
                log.add("host.activate");
                return Status{};
            }
        );

        CHECK_OK(runtime.bind_host_service<IHostService>(
            std::make_shared<HostService>(7),
            "IHostService"
        ));
        CHECK_OK(runtime.start({"consumer_b", "provider_a", "host_consumer_c"}));
        CHECK(runtime.state() == RuntimeState::Running);
        check_order(
            log,
            {"provider.apply",
             "consumer.apply",
             "host.apply=7",
             "provider.activate",
             "consumer.activate",
             "host.activate"}
        );

        const RuntimeStopResult stopped = runtime.stop();
        CHECK(stopped.ok());
        CHECK(runtime.state() == RuntimeState::Stopped);
        check_order(
            log,
            {"host.stop",
             "consumer.stop",
             "provider.stop",
             "host.wait",
             "consumer.wait",
             "provider.wait",
             "host.finalize",
             "consumer.finalize",
             "provider.finalize",
             "host.cleanup",
             "consumer.cleanup",
             "provider.cleanup"}
        );
        const RuntimeStopResult again = runtime.stop();
        CHECK(again.ok());
    }

    /// @brief 强制依赖没有提供者：解析阶段即失败，任何插件都不 apply（日志为空），
    /// @details 运行时进入 Stopped，stop() 返回缓存的同一失败，而不是再次尝试关闭。
    void test_missing_dependency(const std::filesystem::path& root) {
        (void)test_directory(root, "missing-dependency");
        EventLog      log;
        PluginRuntime runtime;
        auto          consumer = make_descriptor("consumer");
        consumer.
            requires
        = {robot_mcap::require_service<ITestServiceA>("ITestServiceA")};
        add_plugin(runtime, consumer, [&log](Context&, Scope&) { log.add("consumer.apply"); });

        const Status status = runtime.start({"consumer"});
        CHECK(!status.ok());
        CHECK(status.detail.find("missing dependency") != std::string::npos);
        CHECK(runtime.state() == RuntimeState::Stopped);
        CHECK(log.events().empty());
        const RuntimeStopResult stopped = runtime.stop();
        CHECK(!stopped.error.ok());
        CHECK(stopped.error.detail.find("missing dependency") != std::string::npos);
    }

    /// @brief 同一服务在一个实例内只允许一个提供者；插件与宿主服务共用一张表，
    /// @details 冲突必须在任何插件代码运行前被发现。
    void test_duplicate_provider(const std::filesystem::path& root) {
        (void)test_directory(root, "duplicate-provider");
        PluginRuntime runtime;
        auto          first = make_descriptor("first");
        first.provides      = {robot_mcap::provide_service<ITestServiceA>("ITestServiceA")};
        auto second         = make_descriptor("second");
        second.provides     = {robot_mcap::provide_service<ITestServiceA>("ITestServiceA")};
        add_plugin(runtime, first);
        add_plugin(runtime, second);

        const Status status = runtime.start({"first", "second"});
        CHECK(!status.ok());
        CHECK(status.detail.find("duplicate provider") != std::string::npos);
    }

    /// @brief 版本不匹配在解析阶段拒绝，不进入 apply。两个子场景分别覆盖插件提供者 v1 对要求 >=2，
    /// @details 以及宿主绑定 v1 对要求 >=2；两条路径都报 version mismatch。
    void test_version_mismatch(const std::filesystem::path& root) {
        (void)test_directory(root, "version-mismatch");
        {
            PluginRuntime runtime;
            auto          provider = make_descriptor("provider");
            provider.provides = {robot_mcap::provide_service<ITestServiceA>("ITestServiceA", 1)};
            auto consumer     = make_descriptor("consumer");
            consumer.
                requires
            = {robot_mcap::require_service<ITestServiceA>("ITestServiceA", 2)};
            add_plugin(runtime, provider);
            add_plugin(runtime, consumer);
            const Status status = runtime.start({"provider", "consumer"});
            CHECK(!status.ok());
            CHECK(status.detail.find("version mismatch") != std::string::npos);
        }
        {
            PluginRuntime runtime;
            auto          consumer = make_descriptor("consumer");
            consumer.
                requires
            = {robot_mcap::require_service<IHostService>("IHostService", 2)};
            add_plugin(runtime, consumer);
            CHECK_OK(runtime.bind_host_service<IHostService>(
                std::make_shared<HostService>(1),
                "IHostService",
                1
            ));
            const Status status = runtime.start({"consumer"});
            CHECK(!status.ok());
            CHECK(status.detail.find("version mismatch") != std::string::npos);
        }
    }

    /// @brief 两个插件互相提供对方依赖的服务。解析器必须在任何插件代码运行前报 dependency cycle，
    /// @details 而不是等到运行时才发现缺依赖。
    void test_cycle(const std::filesystem::path& root) {
        (void)test_directory(root, "cycle");
        PluginRuntime runtime;
        auto          first = make_descriptor("cycle_a");
        first.provides      = {robot_mcap::provide_service<ITestServiceA>("ITestServiceA")};
        first.
            requires
        = {robot_mcap::require_service<ITestServiceB>("ITestServiceB")};
        auto second     = make_descriptor("cycle_b");
        second.provides = {robot_mcap::provide_service<ITestServiceB>("ITestServiceB")};
        second.
            requires
        = {robot_mcap::require_service<ITestServiceA>("ITestServiceA")};
        add_plugin(runtime, first);
        add_plugin(runtime, second);

        const Status status = runtime.start({"cycle_a", "cycle_b"});
        CHECK(!status.ok());
        CHECK(status.detail.find("dependency cycle") != std::string::npos);
    }

    /// @brief apply 中途失败的回滚：stable 已成功 apply 并注册服务，failing
    /// 在注册完四阶段回调后抛异常。
    /// @details 断言回滚对两者都执行四阶段，顺序为逆初始化顺序（failing 先于 stable）。
    ///          stable 的 cleanup 里故意再抛异常，验证单个 cleanup 失败不阻止其余 cleanup，
    ///          并被收集进 cleanup_errors（operation = plugin_cleanup）。
    ///          注意 cleanup 动作按逆注册顺序执行：后注册的 cleanup_throw 先跑，cleanup_ok 后跑。
    void test_mid_apply_failure(const std::filesystem::path& root) {
        (void)test_directory(root, "mid-apply-failure");
        EventLog      log;
        PluginRuntime runtime;

        auto stable     = make_descriptor("stable");
        stable.provides = {robot_mcap::provide_service<ITestServiceA>("ITestServiceA")};
        add_plugin(runtime, stable, [&log](Context& context, Scope& scope) {
            log.add("stable.apply");
            scope.on_stop([&log] { log.add("stable.stop"); });
            scope.on_wait([&log] { log.add("stable.wait"); });
            scope.on_finalize([&log] { log.add("stable.finalize"); });
            scope.on_cleanup([&log] { log.add("stable.cleanup_ok"); });
            scope.on_cleanup([&log] {
                log.add("stable.cleanup_throw");
                throw std::runtime_error("cleanup boom");
            });
            scope.own(context.provide<ITestServiceA>(std::make_shared<TestServiceA>()));
        });

        auto failing = make_descriptor("failing");
        failing.
            requires
        = {robot_mcap::require_service<ITestServiceA>("ITestServiceA")};
        add_plugin(runtime, failing, [&log](Context& context, Scope& scope) {
            log.add("failing.apply");
            const auto service = context.require<ITestServiceA>();
            CHECK(service != nullptr);
            scope.on_stop([&log] { log.add("failing.stop"); });
            scope.on_wait([&log] { log.add("failing.wait"); });
            scope.on_finalize([&log] { log.add("failing.finalize"); });
            scope.on_cleanup([&log] { log.add("failing.cleanup"); });
            throw std::runtime_error("apply boom");
        });

        const Status status = runtime.start({"stable", "failing"});
        CHECK(!status.ok());
        CHECK(status.detail.find("plugin failing apply failed") != std::string::npos);
        CHECK(status.detail.find("apply boom") != std::string::npos);
        check_order(
            log,
            {"stable.apply",
             "failing.apply",
             "failing.stop",
             "stable.stop",
             "failing.wait",
             "stable.wait",
             "failing.finalize",
             "stable.finalize",
             "failing.cleanup",
             "stable.cleanup_throw",
             "stable.cleanup_ok"}
        );
        const RuntimeStopResult stopped = runtime.stop();
        CHECK(!stopped.error.ok());
        CHECK(!stopped.cleanup_errors.empty());
        bool found_cleanup_error = false;
        for (const auto& cleanup : stopped.cleanup_errors) {
            if (cleanup.operation == "plugin_cleanup" &&
                cleanup.detail.find("cleanup boom") != std::string::npos) {
                found_cleanup_error = true;
            }
        }
        CHECK(found_cleanup_error);
    }

    /// @brief activate 失败的回滚：两个插件都完成 apply 后，second.activate 返回错误。
    /// @details 已激活的 first 和 apply 过但 activate 失败的 second 都必须经过 stop/finalize
    /// 释放资源，
    ///          断言关闭顺序 second 先于 first（逆初始化顺序）。
    void test_activate_failure(const std::filesystem::path& root) {
        (void)test_directory(root, "activate-failure");
        EventLog      log;
        PluginRuntime runtime;
        add_plugin(runtime, make_descriptor("first"), [&log](Context&, Scope& scope) {
            log.add("first.apply");
            scope.on_stop([&log] { log.add("first.stop"); });
            scope.on_finalize([&log] { log.add("first.finalize"); });
        });
        add_plugin(
            runtime,
            make_descriptor("second"),
            [&log](Context&, Scope& scope) {
                log.add("second.apply");
                scope.on_stop([&log] { log.add("second.stop"); });
                scope.on_finalize([&log] { log.add("second.finalize"); });
            },
            [] { return Status{"activate", {}, "activate boom"}; }
        );

        const Status status = runtime.start({"first", "second"});
        CHECK(!status.ok());
        CHECK(status.detail.find("plugin second activate failed") != std::string::npos);
        CHECK(status.detail.find("activate boom") != std::string::npos);
        check_order(
            log,
            {"first.apply",
             "second.apply",
             "second.stop",
             "first.stop",
             "second.finalize",
             "first.finalize"}
        );
    }

    /// @details 在 apply 里启动工作线程的插件，模拟真实数据源线程：stop 置位后线程退出，
    ///          wait 阶段 join。线程本身不做断言，只递增计数，供测试观察 wait 之后是否还有工作。
    class ThreadedPlugin final : public IPlugin {
       public:
        explicit ThreadedPlugin(EventLog& log) : log_(log) {
        }

        PluginDescriptor describe() const override {
            return make_descriptor("threaded");
        }

        void apply(Context&, Scope& scope) override {
            log_.add("threaded.apply");
            scope.on_stop([this] {
                log_.add("threaded.stop");
                stop_.store(true);
            });
            scope.on_wait([this] {
                log_.add("threaded.wait");
                if (thread_.joinable()) {
                    thread_.join();
                }
                log_.add("threaded.joined");
            });
            scope.on_finalize([this] { log_.add("threaded.finalize"); });
            scope.on_cleanup([this] { log_.add("threaded.cleanup"); });
            thread_ = std::thread([this] {
                while (!stop_.load()) {
                    callbacks_.fetch_add(1);
                    {
                        std::lock_guard lock(mutex_);
                        first_callback_ = true;
                    }
                    condition_.notify_all();
                    std::this_thread::yield();
                }
            });
        }

        Status activate() override {
            log_.add("threaded.activate");
            return {};
        }

        void wait_for_first_callback() {
            std::unique_lock lock(mutex_);
            condition_.wait(lock, [this] { return first_callback_; });
        }

        int callbacks() const {
            return callbacks_.load();
        }

       private:
        EventLog&               log_;
        std::atomic<bool>       stop_{false};
        std::atomic<int>        callbacks_{0};
        std::thread             thread_;
        std::mutex              mutex_;
        std::condition_variable condition_;
        bool                    first_callback_ = false;
    };

    /// @brief 线程屏障用例：先等到线程确实跑起来，再调用 stop()。
    /// @details stop 阶段置位标志，wait 阶段 join；stop() 返回后回调计数不再增长，
    ///          证明没有线程工作越过 wait 屏障进入 finalize/cleanup。
    void test_threaded_cleanup_barrier(const std::filesystem::path& root) {
        (void)test_directory(root, "threaded-cleanup");
        EventLog      log;
        PluginRuntime runtime;
        auto          plugin = std::make_shared<ThreadedPlugin>(log);
        CHECK_OK(runtime.add_plugin_factory("threaded", [plugin]() -> std::shared_ptr<IPlugin> {
            return plugin;
        }));

        CHECK_OK(runtime.start({"threaded"}));
        plugin->wait_for_first_callback();
        CHECK(plugin->callbacks() > 0);
        const RuntimeStopResult stopped = runtime.stop();
        CHECK(stopped.ok());
        const int callbacks_after_stop = plugin->callbacks();
        CHECK(callbacks_after_stop > 0);
        CHECK(plugin->callbacks() == callbacks_after_stop);
        check_order(
            log,
            {"threaded.apply",
             "threaded.activate",
             "threaded.stop",
             "threaded.wait",
             "threaded.joined",
             "threaded.finalize",
             "threaded.cleanup"}
        );
    }

    /// @brief 多实例隔离：两个 runtime 各自绑定值不同的 IHostService，断言插件拿到各自实例的服务。
    /// @details 第三个 runtime 启动失败不得影响第二个；停止第一个也不得影响第二个的 Running 状态。
    void test_cross_instance_isolation(const std::filesystem::path& root) {
        (void)test_directory(root, "cross-instance");
        EventLog      first_log;
        EventLog      second_log;
        PluginRuntime first;
        PluginRuntime second;

        auto make_consumer = [](EventLog& log) {
            auto descriptor = make_descriptor("host_consumer");
            descriptor.
                requires
            = {robot_mcap::require_service<IHostService>("IHostService")};
            return std::make_pair(descriptor, [&log](Context& context, Scope&) {
                log.add("host=" + std::to_string(context.require<IHostService>()->value()));
            });
        };

        auto first_consumer = make_consumer(first_log);
        add_plugin(first, first_consumer.first, first_consumer.second);
        auto second_consumer = make_consumer(second_log);
        add_plugin(second, second_consumer.first, second_consumer.second);

        CHECK_OK(
            first.bind_host_service<IHostService>(std::make_shared<HostService>(1), "IHostService")
        );
        CHECK_OK(
            second.bind_host_service<IHostService>(std::make_shared<HostService>(2), "IHostService")
        );
        CHECK_OK(first.start({"host_consumer"}));
        CHECK_OK(second.start({"host_consumer"}));
        CHECK(first_log.events() == std::vector<std::string>{"host=1"});
        CHECK(second_log.events() == std::vector<std::string>{"host=2"});

        /// @note 用缺失强制依赖制造启动失败；它在解析阶段就结束，不触碰其他 runtime 的注册表。
        PluginRuntime failing;
        auto          missing = make_descriptor("missing");
        missing.
            requires
        = {robot_mcap::require_service<ITestServiceA>("ITestServiceA")};
        add_plugin(failing, missing);
        CHECK(!failing.start({"missing"}).ok());
        CHECK(second.state() == RuntimeState::Running);
        CHECK(second_log.events() == std::vector<std::string>{"host=2"});

        CHECK(first.stop().ok());
        CHECK(first.state() == RuntimeState::Stopped);
        CHECK(second.state() == RuntimeState::Running);
        CHECK(second_log.events() == std::vector<std::string>{"host=2"});
        CHECK(second.stop().ok());
    }

    /// @brief 可选依赖的三种状态：缺失、存在、提供者版本低于 min_version。
    /// @details 三者都不得阻止 start；插件只能用 find() 观察能力，可选依赖缺失或过旧时返回
    /// nullptr，
    ///          不会像 require() 那样抛异常。第二段因为版本满足，可选依赖仍形成依赖边，provider 先
    ///          apply。 第三段版本不满足时没有依赖边，optional 会先于 provider
    ///          apply，所以它锁定的是 “start 不失败且 find
    ///          为空”，并不单独区分版本检查与提供者尚未注册。
    void test_optional_dependency(const std::filesystem::path& root) {
        (void)test_directory(root, "optional-dependency");
        {
            EventLog      log;
            PluginRuntime runtime;
            auto          consumer = make_descriptor("optional");
            consumer.
                requires
            = {robot_mcap::require_service<ITestServiceA>("ITestServiceA", 1, true)};
            add_plugin(runtime, consumer, [&log](Context& context, Scope&) {
                const auto service = context.find<ITestServiceA>();
                CHECK(service == nullptr);
                log.add("optional.missing");
            });
            CHECK_OK(runtime.start({"optional"}));
            CHECK(runtime.stop().ok());
            CHECK(log.events() == std::vector<std::string>{"optional.missing"});
        }
        {
            EventLog      log;
            PluginRuntime runtime;
            auto          provider = make_descriptor("provider");
            provider.provides      = {robot_mcap::provide_service<ITestServiceA>("ITestServiceA")};
            add_plugin(runtime, provider, [](Context& context, Scope& scope) {
                scope.own(context.provide<ITestServiceA>(std::make_shared<TestServiceA>()));
            });
            auto consumer = make_descriptor("optional");
            consumer.
                requires
            = {robot_mcap::require_service<ITestServiceA>("ITestServiceA", 1, true)};
            add_plugin(runtime, consumer, [&log](Context& context, Scope&) {
                const auto service = context.find<ITestServiceA>();
                CHECK(service != nullptr);
                log.add("optional.present");
            });
            CHECK_OK(runtime.start({"optional", "provider"}));
            CHECK(runtime.stop().ok());
            CHECK(log.events() == std::vector<std::string>{"optional.present"});
        }
        {
            /// @note 本段模拟可选提供者版本过旧：能力应视为不可用，但 start 仍须成功。
            EventLog      log;
            PluginRuntime runtime;
            auto          provider = make_descriptor("provider");
            provider.provides = {robot_mcap::provide_service<ITestServiceA>("ITestServiceA", 1)};
            add_plugin(runtime, provider, [](Context& context, Scope& scope) {
                scope.own(context.provide<ITestServiceA>(std::make_shared<TestServiceA>()));
            });
            auto consumer = make_descriptor("optional");
            consumer.
                requires
            = {robot_mcap::require_service<ITestServiceA>("ITestServiceA", 2, true)};
            add_plugin(runtime, consumer, [&log](Context& context, Scope&) {
                const auto service = context.find<ITestServiceA>();
                CHECK(service == nullptr);
                log.add("optional.old_missing");
            });
            CHECK_OK(runtime.start({"optional", "provider"}));
            CHECK(runtime.stop().ok());
            CHECK(log.events() == std::vector<std::string>{"optional.old_missing"});
        }
    }

    /// @brief 描述符自校验与 Context 访问控制：
    /// @details 1) 同一插件重复声明同一服务，在解析前被拒；
    ///          2) 提供者声明了服务却没真正注册，apply 后的提供校验报 did not provide declared
    ///          service，
    ///             依赖者因此不 apply（日志里只有 provider.apply）；
    ///          3) 通过 Context 访问描述符未声明的依赖或提供时抛出，被运行时包装成 apply failed。
    void test_descriptor_and_context_errors(const std::filesystem::path& root) {
        (void)test_directory(root, "descriptor-errors");
        {
            PluginRuntime runtime;
            auto          descriptor = make_descriptor("duplicate-provides");
            descriptor.provides      = {
                robot_mcap::provide_service<ITestServiceA>("ITestServiceA"),
                robot_mcap::provide_service<ITestServiceA>("ITestServiceA")
            };
            add_plugin(runtime, descriptor);
            const Status status = runtime.start({"duplicate-provides"});
            CHECK(!status.ok());
            CHECK(status.detail.find("duplicate provision") != std::string::npos);
        }
        {
            EventLog      log;
            PluginRuntime runtime;
            auto          descriptor = make_descriptor("missing-provides");
            descriptor.provides = {robot_mcap::provide_service<ITestServiceA>("ITestServiceA")};
            add_plugin(runtime, descriptor, [&log](Context&, Scope&) {
                log.add("provider.apply");
            });
            auto consumer = make_descriptor("consumer");
            consumer.
                requires
            = {robot_mcap::require_service<ITestServiceA>("ITestServiceA")};
            add_plugin(runtime, consumer, [&log](Context&, Scope&) { log.add("consumer.apply"); });
            const Status status = runtime.start({"missing-provides", "consumer"});
            CHECK(!status.ok());
            CHECK(status.detail.find("did not provide declared service") != std::string::npos);
            CHECK(log.events() == std::vector<std::string>{"provider.apply"});
        }
        {
            PluginRuntime runtime;
            add_plugin(
                runtime,
                make_descriptor("undeclared-require"),
                [](Context& context, Scope&) { (void)context.require<ITestServiceA>(); }
            );
            const Status status = runtime.start({"undeclared-require"});
            CHECK(!status.ok());
            CHECK(status.detail.find("not declared as a requirement") != std::string::npos);
        }
        {
            PluginRuntime runtime;
            add_plugin(
                runtime,
                make_descriptor("undeclared-provide"),
                [](Context& context, Scope&) {
                    (void)context.provide<ITestServiceA>(std::make_shared<TestServiceA>());
                }
            );
            const Status status = runtime.start({"undeclared-provide"});
            CHECK(!status.ok());
            CHECK(status.detail.find("not declared as a provision") != std::string::npos);
        }
    }

    /// @brief 运行时生命周期是一次性的：start 前 stop 报错但不消耗实例（之后仍可 start）；
    /// @details start 后 stop 成功且再次 stop 幂等，而 stop 之后再 start 必须失败。
    ///          未知插件 id 和重复选择使运行时进入 Stopped；重复工厂注册只返回错误，状态仍为
    ///          Created。
    void test_runtime_lifecycle_errors(const std::filesystem::path& root) {
        (void)test_directory(root, "runtime-lifecycle");
        {
            PluginRuntime           runtime;
            const RuntimeStopResult stopped = runtime.stop();
            CHECK(!stopped.error.ok());
            CHECK(runtime.state() == RuntimeState::Created);
            add_plugin(runtime, make_descriptor("simple"));
            CHECK_OK(runtime.start({"simple"}));
            CHECK(runtime.state() == RuntimeState::Running);
            CHECK(runtime.stop().ok());
            CHECK(runtime.state() == RuntimeState::Stopped);
            CHECK(runtime.stop().ok());
            CHECK(!runtime.start({"simple"}).ok());
        }
        {
            PluginRuntime runtime;
            CHECK(!runtime.start({"missing"}).ok());
            CHECK(runtime.state() == RuntimeState::Stopped);
        }
        {
            PluginRuntime runtime;
            add_plugin(runtime, make_descriptor("duplicate"));
            const Status status = runtime.start({"duplicate", "duplicate"});
            CHECK(!status.ok());
            CHECK(status.detail.find("duplicate plugin selection") != std::string::npos);
            CHECK(runtime.state() == RuntimeState::Stopped);
            CHECK(!runtime.start({"duplicate"}).ok());
        }
        {
            PluginRuntime runtime;
            auto          factory = []() -> std::shared_ptr<IPlugin> {
                return std::make_shared<TestPlugin>(
                    make_descriptor("duplicate-factory"),
                    nullptr,
                    nullptr
                );
            };
            CHECK_OK(runtime.add_plugin_factory("duplicate-factory", factory));
            const Status status = runtime.add_plugin_factory("duplicate-factory", factory);
            CHECK(!status.ok());
            CHECK(status.detail.find("duplicate plugin factory") != std::string::npos);
        }
    }

    /// @brief RecordingFlow 的接线检查：attach_sink 要求 sink 的输出目录与 StartContext 一致，
    /// @details 防止预检针对的目录和实际落盘目录分离；不一致时 attach 直接失败。
    ///          start 先跑内置预检（output_writable、free_space）再启动 sink；
    ///          stop 幂等，第二次不再调用 sink.stop。
    ///          PostCheckState 目前只有 NotRequested，本任务不请求后校验。
    void test_flow_prechecks_and_postcheck(const std::filesystem::path& root) {
        const auto directory = test_directory(root, "flow-prechecks");
        EventLog   log;
        auto mismatched = std::make_shared<FakeSink>(log, test_directory(root, "flow-mismatch"));
        RecordingFlow mismatched_flow(StartContext{directory, 0});
        const Status  attached_mismatch = mismatched_flow.attach_sink(mismatched);
        CHECK(!attached_mismatch.ok());
        CHECK(attached_mismatch.detail.find("does not match") != std::string::npos);

        auto          sink = std::make_shared<FakeSink>(log, directory);
        RecordingFlow flow(StartContext{directory, 0});
        CHECK_OK(flow.attach_sink(sink));
        CHECK(!flow.recording());

        CHECK_OK(flow.start());
        CHECK(flow.recording());
        CHECK(sink->start_calls == 1);
        CHECK(flow.result().start == robot_mcap::FlowStartState::Started);
        CHECK(flow.result().prechecks.size() == 2);

        const RecordingFlowResult result = flow.stop();
        CHECK(result.start == robot_mcap::FlowStartState::Started);
        CHECK(result.stop.has_value());
        CHECK(result.stop->ok());
        CHECK(result.post_check == robot_mcap::PostCheckState::NotRequested);
        CHECK(!flow.recording());
        CHECK(sink->stop_calls == 1);
        const RecordingFlowResult repeated = flow.stop();
        CHECK(repeated.stop.has_value());
        CHECK(repeated.stop->ok());
        CHECK(sink->stop_calls == 1);
        check_order(log, {"sink.start", "sink.stop"});
    }

    /// @brief 预检失败的两个真实注入：
    /// @details 1) 输出路径是普通文件，create_directories 或写探测文件必然失败；
    ///          2) required_free_bytes 设为 uint64 最大值，任何真实磁盘都不够。
    ///          断言核心从未启动（sink.start_calls == 0），失败由 precheck 操作返回；
    ///          flow.stop() 也不得调用 sink.stop()，因为不存在已启动的核心。
    void test_flow_precheck_failures(const std::filesystem::path& root) {
        const auto directory = test_directory(root, "flow-precheck-failures");
        {
            const auto blocked = directory / "not-a-directory";
            {
                std::ofstream file(blocked);
                file << "x";
            }
            EventLog      log;
            auto          sink = std::make_shared<FakeSink>(log, blocked);
            RecordingFlow flow(StartContext{blocked, 0});
            CHECK_OK(flow.attach_sink(sink));
            const Status status = flow.start();
            CHECK(!status.ok());
            CHECK(status.operation == "precheck");
            CHECK(status.detail.find("output_writable") != std::string::npos);
            CHECK(sink->start_calls == 0);
            CHECK(!flow.recording());
            const RecordingFlowResult result = flow.result();
            CHECK(result.start == robot_mcap::FlowStartState::Failed);
            CHECK(!result.start_error.ok());
            CHECK(result.start_error.detail.find("output_writable") != std::string::npos);
            CHECK(!result.stop.has_value());
            const RecordingFlowResult stopped = flow.stop();
            CHECK(!stopped.stop.has_value());
            CHECK(sink->stop_calls == 0);
        }
        {
            EventLog      log;
            auto          sink = std::make_shared<FakeSink>(log, directory);
            RecordingFlow flow(StartContext{directory, std::numeric_limits<std::uint64_t>::max()});
            CHECK_OK(flow.attach_sink(sink));
            const Status status = flow.start();
            CHECK(!status.ok());
            CHECK(status.operation == "precheck");
            CHECK(status.detail.find("free_space") != std::string::npos);
            CHECK(sink->start_calls == 0);
            CHECK(flow.result().start == robot_mcap::FlowStartState::Failed);
            CHECK(!flow.result().stop.has_value());
            CHECK(sink->stop_calls == 0);
        }
    }

    /// @brief 模拟核心 start 失败（例如目录不可写、磁盘错误）：flow 记录 sink_start 错误并进入
    /// Failed。
    /// @details 此时不得调用 sink.stop()——核心没有成功启动，之后 flow.stop() 也不产生 stop 结果。
    void test_flow_sink_start_failure(const std::filesystem::path& root) {
        const auto directory = test_directory(root, "flow-sink-start-failure");
        EventLog   log;
        auto       sink  = std::make_shared<FakeSink>(log, directory);
        sink->fail_start = true;
        RecordingFlow flow(StartContext{directory, 0});
        CHECK_OK(flow.attach_sink(sink));
        const Status status = flow.start();
        CHECK(!status.ok());
        CHECK(status.operation == "sink_start");
        CHECK(flow.result().start == robot_mcap::FlowStartState::Failed);
        CHECK(!flow.result().start_error.ok());
        CHECK(!flow.result().stop.has_value());
        CHECK(sink->start_calls == 1);
        CHECK(sink->stop_calls == 0);
        const RecordingFlowResult stopped = flow.stop();
        CHECK(!stopped.stop.has_value());
        CHECK(sink->stop_calls == 0);
    }

    /// @details 模拟数据源在 activate 阶段失败（例如通道注册或首个订阅失败）。
    ///          它依赖 recording_flow 提供的 IMessageSink/IRecordingStatus，
    ///          解析顺序因此保证 flow 先 apply 和 activate。
    class FailingActivatePlugin final : public IPlugin {
       public:
        PluginDescriptor describe() const override {
            PluginDescriptor descriptor;
            descriptor.id = "failing_source";
            descriptor.
                requires
            = {
                robot_mcap::require_service<robot_mcap::IMessageSink>("IMessageSink"),
                robot_mcap::require_service<robot_mcap::IRecordingStatus>("IRecordingStatus"),
            };
            return descriptor;
        }
        void apply(Context& context, Scope&) override {
            (void)context.require<robot_mcap::IMessageSink>();
            (void)context.require<robot_mcap::IRecordingStatus>();
        }
        Status activate() override {
            return {"activate", {}, "source activate boom"};
        }
    };

    /// @brief 回滚经过 finalize 的场景：recording_flow 先 activate，核心真正启动；随后
    /// failing_source
    /// @details activate 失败，运行时回滚。flow 的 finalize 动作调用
    /// flow.stop()，所以核心会收到一次 stop。
    ///          FakeSink 不产生真实会话；真实 MCAP 收尾由
    ///          test_source_before_flow_and_finalize_submit 和 test_core_recording_without_plugins
    ///          覆盖。
    void test_flow_activation_failure_after_start(const std::filesystem::path& root) {
        const auto    directory = test_directory(root, "flow-activation-failure");
        EventLog      log;
        auto          sink = std::make_shared<FakeSink>(log, directory);
        auto          flow = std::make_shared<RecordingFlow>(StartContext{directory, 0});
        PluginRuntime runtime;
        CHECK_OK(runtime.bind_host_service<IRecordingSink>(sink, "IRecordingSink"));
        CHECK_OK(
            runtime.add_plugin_factory("recording_flow", robot_mcap::recording_flow_factory(flow))
        );
        CHECK_OK(runtime.add_plugin_factory("failing_source", []() -> std::shared_ptr<IPlugin> {
            return std::make_shared<FailingActivatePlugin>();
        }));
        const Status status = runtime.start({"failing_source", "recording_flow"});
        CHECK(!status.ok());
        CHECK(status.detail.find("failing_source activate failed") != std::string::npos);
        CHECK(status.detail.find("source activate boom") != std::string::npos);
        CHECK(sink->start_calls == 1);
        /// @details flow 先于失败插件启动，回滚必须走 finalize 停止核心；FakeSink 记录到一次 start
        /// 和一次
        ///          stop。 runtime.stop() 返回的是 start 时缓存的失败。
        CHECK(sink->stop_calls == 1);
        CHECK(flow->result().start == robot_mcap::FlowStartState::Started);
        CHECK(flow->result().stop.has_value());
        CHECK(flow->result().stop->ok());
        CHECK(!runtime.stop().ok());
    }

    /// @details 模拟真实的预检失败：例如没有可订阅的 topic 或配置不满足。
    ///          通过 ok=false + detail 返回，而不是抛异常。
    class FailingPrecheck final : public robot_mcap::IPrecheck {
       public:
        explicit FailingPrecheck(EventLog& log) : log_(log) {
        }
        robot_mcap::PrecheckResult run(const StartContext&) override {
            log_.add("extra.run");
            return {"", false, "blocked by test"};
        }

       private:
        EventLog& log_;
    };

    /// @brief 预检注册与 flow 插件的组合。
    /// @details 第一段中 extra_precheck 在 apply 里通过 IPrecheckRegistry 注册一个必失败的检查；
    ///          flow 在 activate 时运行预检，失败使整个 start 失败且核心未启动。
    ///          断言 extra.apply 先于 extra.run——所有插件的 apply 完成后才进入 activate 阶段。
    ///          第二段只有 recording_flow：start 后核心在录制，runtime.stop 通过 finalize
    ///          停止核心。
    void test_flow_plugin_and_precheck_registration(const std::filesystem::path& root) {
        const auto directory = test_directory(root, "flow-plugin");
        {
            EventLog      log;
            auto          flow = std::make_shared<RecordingFlow>(StartContext{directory, 0});
            auto          sink = std::make_shared<FakeSink>(log, directory);
            PluginRuntime runtime;
            CHECK_OK(runtime.bind_host_service<IRecordingSink>(sink, "IRecordingSink"));
            CHECK_OK(runtime.add_plugin_factory(
                "recording_flow",
                robot_mcap::recording_flow_factory(flow)
            ));
            auto extra = make_descriptor("extra_precheck");
            extra.
                requires
            = {robot_mcap::require_service<robot_mcap::IPrecheckRegistry>("IPrecheckRegistry")};
            add_plugin(runtime, extra, [&log](Context& context, Scope& scope) {
                auto registry = context.require<robot_mcap::IPrecheckRegistry>();
                scope.own(registry->add("extra", std::make_shared<FailingPrecheck>(log)));
                log.add("extra.apply");
            });

            const Status status = runtime.start({"recording_flow", "extra_precheck"});
            CHECK(!status.ok());
            CHECK(status.detail.find("precheck") != std::string::npos);
            CHECK(status.detail.find("blocked by test") != std::string::npos);
            CHECK(sink->start_calls == 0);
            CHECK(sink->stop_calls == 0);
            CHECK(flow->result().start == robot_mcap::FlowStartState::Failed);
            CHECK(!flow->result().stop.has_value());
            check_order(log, {"extra.apply", "extra.run"});
            CHECK(!runtime.stop().ok());
        }
        {
            EventLog      log;
            auto          flow = std::make_shared<RecordingFlow>(StartContext{directory, 0});
            auto          sink = std::make_shared<FakeSink>(log, directory);
            PluginRuntime runtime;
            CHECK_OK(runtime.bind_host_service<IRecordingSink>(sink, "IRecordingSink"));
            CHECK_OK(runtime.add_plugin_factory(
                "recording_flow",
                robot_mcap::recording_flow_factory(flow)
            ));
            CHECK_OK(runtime.start({"recording_flow"}));
            CHECK(flow->recording());
            CHECK(sink->start_calls == 1);
            const RuntimeStopResult stopped = runtime.stop();
            CHECK(stopped.ok());
            CHECK(sink->stop_calls == 1);
            CHECK(!flow->recording());
            CHECK(flow->result().stop.has_value());
            CHECK(flow->result().stop->ok());
            CHECK(flow->result().post_check == robot_mcap::PostCheckState::NotRequested);
            check_order(log, {"sink.start", "sink.stop"});
        }
    }

    /// @details 模拟真实数据源：activate 时先确认 recording 已为 true（flow 已启动核心），
    ///          再注册通道并提交首条消息；finalize 时提交最后一条消息。
    ///          finalize 在 flow 的 finalize 之前运行（关闭阶段逆初始化顺序），数据源因此能在
    ///          写线程关闭前把末条消息交给核心；若放到 cleanup 或 flow 停止之后，提交会被拒收。
    ///          依赖 IMessageSink/IRecordingStatus 也决定了解析顺序：flow 必须先提供服务。
    class SourcePlugin final : public IPlugin {
       public:
        explicit SourcePlugin(EventLog& log) : log_(log) {
        }

        PluginDescriptor describe() const override {
            PluginDescriptor descriptor;
            descriptor.id = "source";
            descriptor.
                requires
            = {
                robot_mcap::require_service<robot_mcap::IMessageSink>("IMessageSink"),
                robot_mcap::require_service<robot_mcap::IRecordingStatus>("IRecordingStatus"),
            };
            return descriptor;
        }

        void apply(Context& context, Scope& scope) override {
            sink_   = context.require<robot_mcap::IMessageSink>();
            status_ = context.require<robot_mcap::IRecordingStatus>();
            log_.add("source.apply");
            scope.on_finalize([this] {
                OwnedMessage last;
                last.log_time_ns             = 2;
                last.sequence                = 2;
                last.data                    = {std::byte{0x02}};
                const SubmitResult submitted = sink_->submit_owned(channel_, std::move(last));
                if (!submitted.ok()) {
                    throw std::runtime_error("final source submit failed");
                }
                log_.add("source.finalize");
            });
        }

        Status activate() override {
            if (!status_->recording()) {
                return {"source_activate", {}, "recording flow is not started"};
            }
            const ChannelSpec spec{
                "/flow/source",
                "raw",
                std::nullopt,
                robot_mcap::PublishTimePolicy::LogTimeOnly
            };
            const Status registered = sink_->register_channel(spec, channel_);
            if (!registered.ok()) {
                return registered;
            }
            OwnedMessage first;
            first.log_time_ns            = 1;
            first.sequence               = 1;
            first.data                   = {std::byte{0x01}};
            const SubmitResult submitted = sink_->submit_owned(channel_, std::move(first));
            if (!submitted.ok()) {
                return submitted.status;
            }
            log_.add("source.activate");
            return {};
        }

       private:
        EventLog&                                     log_;
        std::shared_ptr<robot_mcap::IMessageSink>     sink_;
        std::shared_ptr<robot_mcap::IRecordingStatus> status_;
        ChannelId                                     channel_ = 0;
    };

    /// @brief 端到端组合：真实 Recorder + CoreRecordingSink + RecordingFlowPlugin。
    /// @details 选择顺序 source 在前，但 source 依赖 flow 提供的服务，解析器必须把 flow 排到前面。
    ///          停止后直接读 MCAP，断言通道 topic 与消息数恰为 2（activate 的首条 + finalize
    ///          的末条）， 证明 finalize 提交确实发生在核心关闭写线程之前。
    void test_source_before_flow_and_finalize_submit(const std::filesystem::path& root) {
        const auto                  directory = test_directory(root, "source-flow");
        EventLog                    log;
        robot_mcap::RecorderOptions options;
        options.parent_directory = directory;
        options.session_id       = "source-flow";
        auto recorder            = std::make_shared<robot_mcap::Recorder>(options);
        auto sink                = std::make_shared<robot_mcap::CoreRecordingSink>(recorder);
        auto flow                = std::make_shared<RecordingFlow>(StartContext{directory, 0});

        PluginRuntime runtime;
        CHECK_OK(runtime.bind_host_service<IRecordingSink>(sink, "IRecordingSink"));
        CHECK_OK(
            runtime.add_plugin_factory("recording_flow", robot_mcap::recording_flow_factory(flow))
        );
        CHECK_OK(runtime.add_plugin_factory("source", [&log]() -> std::shared_ptr<IPlugin> {
            return std::make_shared<SourcePlugin>(log);
        }));

        CHECK_OK(runtime.start({"source", "recording_flow"}));
        CHECK(flow->recording());
        CHECK(flow->result().start == robot_mcap::FlowStartState::Started);
        check_order(log, {"source.apply", "source.activate"});

        const RuntimeStopResult stopped = runtime.stop();
        CHECK(stopped.ok());
        check_order(log, {"source.activate", "source.finalize"});
        CHECK(flow->result().stop.has_value());
        CHECK(flow->result().stop->ok());
        CHECK(flow->result().stop->file_state == robot_mcap::FileState::Finalized);

        mcap::McapReader reader;
        CHECK(reader.open((directory / "source-flow" / "data_0000.mcap").string()).ok());
        std::size_t messages = 0;
        auto        view     = reader.readMessages();
        for (auto iterator = view.begin(); iterator != view.end(); ++iterator) {
            CHECK(iterator->channel->topic == "/flow/source");
            ++messages;
        }
        CHECK(view.status().ok());
        CHECK(messages == 2);
        reader.close();
    }

    /// @details 模拟会查询当前录制状态的预检（例如把状态写进报告）：run 内回调 IRecordingStatus 的
    ///          result()/recording()。RecordingFlow::start
    ///          必须在释放自身互斥锁后运行预检，否则自锁。 持有 weak_ptr 避免预检与 flow
    ///          形成引用环（flow 的注册表持有预检对象）。
    class ReentrantPrecheck final : public robot_mcap::IPrecheck {
       public:
        explicit ReentrantPrecheck(std::weak_ptr<robot_mcap::IRecordingStatus> status)
            : status_(std::move(status)) {
        }

        robot_mcap::PrecheckResult run(const StartContext&) override {
            if (auto status = status_.lock()) {
                (void)status->result();
                (void)status->recording();
            }
            return {"", true, {}};
        }

       private:
        std::weak_ptr<robot_mcap::IRecordingStatus> status_;
    };

    /// @note 锁定预检可重入查询 flow 状态而不死锁；用 FakeSink，不涉及真实写盘。
    void test_precheck_reentrancy(const std::filesystem::path& root) {
        const auto directory = test_directory(root, "precheck-reentrant");
        EventLog   log;
        auto       sink = std::make_shared<FakeSink>(log, directory);
        auto       flow = std::make_shared<RecordingFlow>(StartContext{directory, 0});
        CHECK_OK(flow->attach_sink(sink));
        auto handle =
            flow->precheck_registry()->add("reentrant", std::make_shared<ReentrantPrecheck>(flow));
        CHECK_OK(flow->start());
        CHECK(sink->start_calls == 1);
        CHECK(flow->result().start == robot_mcap::FlowStartState::Started);
        const RecordingFlowResult result = flow->stop();
        CHECK(result.stop.has_value());
        CHECK(result.stop->ok());
    }

    /// @details 模拟插件预检实现抛异常（插件 bug）：注册表必须把异常转成失败的 PrecheckResult，
    ///          让 flow 返回普通错误，而不是让异常穿透 start。
    class ThrowingPrecheck final : public robot_mcap::IPrecheck {
       public:
        robot_mcap::PrecheckResult run(const StartContext&) override {
            throw std::runtime_error("precheck boom");
        }
    };

    /// @note 记录自己运行过的预检，用来证明抛异常的预检不会阻断后面的预检。
    class RecordingPrecheck final : public robot_mcap::IPrecheck {
       public:
        explicit RecordingPrecheck(EventLog& log) : log_(log) {
        }
        robot_mcap::PrecheckResult run(const StartContext&) override {
            log_.add("precheck.ok");
            return {"", true, {}};
        }

       private:
        EventLog& log_;
    };

    /// @brief 预检注册表边界：与内置检查同名的注册被拒；抛异常的预检记为失败结果；
    /// @details 其余预检仍执行；run_all 后注册表关闭，再注册抛异常而不是被静默忽略。
    ///          result.prechecks 同时包含 throwing 失败和 ok 成功；>=4 是内置两项加两个新增。
    void test_precheck_registry_edges(const std::filesystem::path& root) {
        const auto    directory = test_directory(root, "precheck-registry");
        EventLog      log;
        auto          sink = std::make_shared<FakeSink>(log, directory);
        RecordingFlow flow(StartContext{directory, 0});
        CHECK_OK(flow.attach_sink(sink));
        auto registry = flow.precheck_registry();

        bool duplicate_name = false;
        try {
            (void)registry->add("output_writable", std::make_shared<RecordingPrecheck>(log));
        } catch (const std::exception&) {
            duplicate_name = true;
        }
        CHECK(duplicate_name);

        auto         throwing = registry->add("throwing", std::make_shared<ThrowingPrecheck>());
        auto         okay     = registry->add("ok", std::make_shared<RecordingPrecheck>(log));
        const Status status   = flow.start();
        CHECK(!status.ok());
        CHECK(status.operation == "precheck");
        CHECK(status.detail.find("throwing") != std::string::npos);
        CHECK(status.detail.find("precheck boom") != std::string::npos);
        CHECK(sink->start_calls == 0);

        const RecordingFlowResult result = flow.result();
        CHECK(result.start == robot_mcap::FlowStartState::Failed);
        CHECK(!result.stop.has_value());
        CHECK(result.prechecks.size() >= 4);
        bool saw_throwing = false;
        bool saw_ok       = false;
        for (const auto& precheck : result.prechecks) {
            if (precheck.name == "throwing" && !precheck.ok) {
                saw_throwing = true;
            }
            if (precheck.name == "ok" && precheck.ok) {
                saw_ok = true;
            }
        }
        CHECK(saw_throwing);
        CHECK(saw_ok);
        bool ok_ran = false;
        for (const auto& event : log.events()) {
            if (event == "precheck.ok") {
                ok_ran = true;
            }
        }
        CHECK(ok_ran);

        bool closed = false;
        try {
            (void)registry->add("late", std::make_shared<RecordingPrecheck>(log));
        } catch (const std::exception&) {
            closed = true;
        }
        CHECK(closed);
    }

    /// @details describe() 抛异常模拟插件元数据损坏或初始化逻辑崩溃：运行时必须在创建阶段捕获，
    ///          转成普通 start 错误，而不是让异常穿透。
    class ThrowingDescribePlugin final : public IPlugin {
       public:
        PluginDescriptor describe() const override {
            throw std::runtime_error("describe boom");
        }
        void apply(Context&, Scope&) override {
        }
    };

    /// @brief 宿主服务绑定与插件创建的失败面：
    /// @details - 重复服务名、空指针、空名字、非正版本都必须被拒；
    ///          - start 之后不能再 bind_host_service；
    ///          - 工厂返回 null、工厂抛异常、describe 抛异常都转为 start 错误并进入 Stopped。
    void test_host_and_creation_errors(const std::filesystem::path& root) {
        (void)test_directory(root, "host-creation-errors");
        {
            PluginRuntime runtime;
            auto          service = std::make_shared<HostService>(1);
            CHECK_OK(runtime.bind_host_service<IHostService>(service, "IHostService"));
            const Status duplicate =
                runtime.bind_host_service<IHostService>(service, "IHostService");
            CHECK(!duplicate.ok());
            CHECK(duplicate.detail.find("duplicate provider") != std::string::npos);
            const Status null_service =
                runtime.bind_host_service<IHostService>(std::shared_ptr<IHostService>(), "null");
            CHECK(!null_service.ok());
            const Status empty_name =
                runtime.bind_host_service<IHostService>(std::make_shared<HostService>(1), "");
            CHECK(!empty_name.ok());
            const Status bad_version =
                runtime.bind_host_service<IHostService>(std::make_shared<HostService>(1), "bad", 0);
            CHECK(!bad_version.ok());
        }
        {
            PluginRuntime runtime;
            add_plugin(runtime, make_descriptor("simple"));
            CHECK_OK(runtime.start({"simple"}));
            const Status late = runtime.bind_host_service<IHostService>(
                std::make_shared<HostService>(1),
                "IHostService"
            );
            CHECK(!late.ok());
            CHECK(late.detail.find("before start") != std::string::npos);
            CHECK(runtime.stop().ok());
        }
        {
            PluginRuntime runtime;
            CHECK_OK(runtime.add_plugin_factory("null", []() -> std::shared_ptr<IPlugin> {
                return nullptr;
            }));
            const Status status = runtime.start({"null"});
            CHECK(!status.ok());
            CHECK(status.detail.find("returned null") != std::string::npos);
        }
        {
            PluginRuntime runtime;
            CHECK_OK(runtime.add_plugin_factory("throw_factory", []() -> std::shared_ptr<IPlugin> {
                throw std::runtime_error("factory boom");
            }));
            const Status status = runtime.start({"throw_factory"});
            CHECK(!status.ok());
            CHECK(status.detail.find("factory boom") != std::string::npos);
        }
        {
            PluginRuntime runtime;
            CHECK_OK(runtime.add_plugin_factory("throw_describe", []() -> std::shared_ptr<IPlugin> {
                return std::make_shared<ThrowingDescribePlugin>();
            }));
            const Status status = runtime.start({"throw_describe"});
            CHECK(!status.ok());
            CHECK(status.detail.find("describe boom") != std::string::npos);
        }
    }

    /// @details 模拟在 apply 中启动后台线程、随后初始化失败的插件（线程已跑起来，后续步骤出错）。
    ///          先提供服务再抛异常，以覆盖“已注册服务随回滚撤销”；回滚必须仍对它执行四阶段：
    ///          stop 置位让线程退出，wait join 线程；跳过 wait 直接销毁对象会 use-after-free。
    class RollbackThreadPlugin final : public IPlugin {
       public:
        explicit RollbackThreadPlugin(EventLog& log) : log_(log) {
        }

        PluginDescriptor describe() const override {
            PluginDescriptor descriptor;
            descriptor.id = "rollback_thread";
            descriptor.
                requires
            = {robot_mcap::require_service<ITestServiceA>("ITestServiceA")};
            descriptor.provides = {robot_mcap::provide_service<ITestServiceB>("ITestServiceB")};
            return descriptor;
        }

        void apply(Context& context, Scope& scope) override {
            CHECK(context.require<ITestServiceA>() != nullptr);
            scope.own(context.provide<ITestServiceB>(std::make_shared<TestServiceB>()));
            log_.add("rollback.apply");
            scope.on_stop([this] {
                log_.add("rollback.stop");
                stop_.store(true);
            });
            scope.on_wait([this] {
                log_.add("rollback.wait");
                if (thread_.joinable()) {
                    thread_.join();
                }
                log_.add("rollback.joined");
            });
            scope.on_finalize([this] { log_.add("rollback.finalize"); });
            scope.on_cleanup([this] { log_.add("rollback.cleanup"); });
            thread_ = std::thread([this] {
                while (!stop_.load()) {
                    callbacks_.fetch_add(1);
                    std::this_thread::yield();
                }
            });
            throw std::runtime_error("rollback boom");
        }

       private:
        EventLog&         log_;
        std::atomic<bool> stop_{false};
        std::atomic<int>  callbacks_{0};
        std::thread       thread_;
    };

    /// @brief 断言失败插件的回滚与 stable 按四阶段逆序交错（rollback 先、stable 后）。
    /// @details dependent 依赖 rollback_thread 提供的服务，但提供者 apply 失败后提供校验不通过，
    ///          dependent.apply 不得出现——依赖者永远不会看到未通过校验的提供者。
    void test_rollback_thread_and_dependent(const std::filesystem::path& root) {
        (void)test_directory(root, "rollback-thread");
        EventLog      log;
        PluginRuntime runtime;

        auto stable     = make_descriptor("stable");
        stable.provides = {robot_mcap::provide_service<ITestServiceA>("ITestServiceA")};
        add_plugin(runtime, stable, [&log](Context& context, Scope& scope) {
            log.add("stable.apply");
            scope.on_stop([&log] { log.add("stable.stop"); });
            scope.on_wait([&log] { log.add("stable.wait"); });
            scope.on_finalize([&log] { log.add("stable.finalize"); });
            scope.on_cleanup([&log] { log.add("stable.cleanup"); });
            scope.own(context.provide<ITestServiceA>(std::make_shared<TestServiceA>()));
        });
        CHECK_OK(
            runtime.add_plugin_factory("rollback_thread", [&log]() -> std::shared_ptr<IPlugin> {
                return std::make_shared<RollbackThreadPlugin>(log);
            })
        );

        auto dependent = make_descriptor("dependent");
        dependent.
            requires
        = {robot_mcap::require_service<ITestServiceB>("ITestServiceB")};
        add_plugin(runtime, dependent, [&log](Context&, Scope&) { log.add("dependent.apply"); });

        const Status status = runtime.start({"stable", "rollback_thread", "dependent"});
        CHECK(!status.ok());
        CHECK(status.detail.find("rollback_thread") != std::string::npos);
        CHECK(status.detail.find("rollback boom") != std::string::npos);
        CHECK(log.events().size() > 0);
        bool dependent_applied = false;
        for (const auto& event : log.events()) {
            if (event == "dependent.apply") {
                dependent_applied = true;
            }
        }
        CHECK(!dependent_applied);
        check_order(
            log,
            {"stable.apply",
             "rollback.apply",
             "rollback.stop",
             "stable.stop",
             "rollback.wait",
             "rollback.joined",
             "stable.wait",
             "rollback.finalize",
             "stable.finalize",
             "rollback.cleanup",
             "stable.cleanup"}
        );
    }

    /// @brief 句柄释放与抛出回调：插件显式持有 RegistrationHandle（不经 scope.own），在 cleanup 里
    /// reset；
    /// @details stop 动作故意抛异常。断言 stop 错误被收集为 cleanup_errors（operation =
    /// plugin_stop），
    ///          后续 wait/finalize/cleanup 仍执行；cleanup 时服务仍注册可用，动作按逆注册顺序执行，
    ///          所以先注册的 handle.reset 在 throwing.cleanup 之后运行，重复 reset
    ///          由句柄自身幂等处理。
    void test_throwing_stop_and_handle_release(const std::filesystem::path& root) {
        (void)test_directory(root, "throwing-stop");
        EventLog      log;
        PluginRuntime runtime;
        auto          descriptor = make_descriptor("throwing");
        descriptor.provides      = {robot_mcap::provide_service<ITestServiceA>("ITestServiceA")};
        add_plugin(runtime, descriptor, [&log](Context& context, Scope& scope) {
            auto handle = std::make_shared<robot_mcap::RegistrationHandle>(
                context.provide<ITestServiceA>(std::make_shared<TestServiceA>())
            );
            scope.on_cleanup([handle, &log] {
                handle->reset();
                log.add("handle.reset");
            });
            scope.on_stop([&log] {
                log.add("throwing.stop");
                throw std::runtime_error("stop boom");
            });
            scope.on_wait([&log] { log.add("throwing.wait"); });
            scope.on_finalize([&log] { log.add("throwing.finalize"); });
            scope.on_cleanup([&log] { log.add("throwing.cleanup"); });
        });

        CHECK_OK(runtime.start({"throwing"}));
        const RuntimeStopResult result = runtime.stop();
        CHECK(!result.error.ok());
        CHECK(!result.cleanup_errors.empty());
        bool stop_error = false;
        for (const auto& error : result.cleanup_errors) {
            if (error.operation == "plugin_stop" &&
                error.detail.find("stop boom") != std::string::npos) {
                stop_error = true;
            }
        }
        CHECK(stop_error);
        check_order(
            log,
            {"throwing.stop",
             "throwing.wait",
             "throwing.finalize",
             "throwing.cleanup",
             "handle.reset"}
        );
    }

    /// @brief 无插件路径：host 直接 attach CoreRecordingSink 并启停 RecordingFlow，不经过
    /// PluginRuntime。
    /// @details 锁定公共 API 支持核心独立使用，stop 返回 file_state=Finalized；MCAP 断言 1 条消息。
    void test_core_recording_without_plugins(const std::filesystem::path& root) {
        const auto                  directory = test_directory(root, "core-flow");
        robot_mcap::RecorderOptions options;
        options.parent_directory = directory;
        options.session_id       = "flow-core";
        auto          recorder   = std::make_shared<robot_mcap::Recorder>(options);
        auto          sink       = std::make_shared<robot_mcap::CoreRecordingSink>(recorder);
        RecordingFlow flow(StartContext{directory, 0});
        CHECK_OK(flow.attach_sink(sink));
        CHECK_OK(flow.start());

        ChannelId channel = 0;
        CHECK_OK(sink->register_channel(
            {"/flow/raw", "raw", std::nullopt, robot_mcap::PublishTimePolicy::LogTimeOnly},
            channel
        ));
        OwnedMessage message;
        message.log_time_ns = 42;
        message.sequence    = 1;
        message.data        = {std::byte{0x01}, std::byte{0x02}};
        CHECK(sink->submit_owned(channel, std::move(message)).ok());

        const RecordingFlowResult result = flow.stop();
        CHECK(result.stop.has_value());
        CHECK(result.stop->ok());
        CHECK(result.stop->file_state == robot_mcap::FileState::Finalized);
        CHECK(result.post_check == robot_mcap::PostCheckState::NotRequested);

        mcap::McapReader reader;
        const auto       data_file = directory / "flow-core" / "data_0000.mcap";
        CHECK(reader.open(data_file.string()).ok());
        std::size_t messages = 0;
        auto        view     = reader.readMessages();
        for (auto iterator = view.begin(); iterator != view.end(); ++iterator) {
            CHECK(iterator->channel->topic == "/flow/raw");
            ++messages;
        }
        CHECK(view.status().ok());
        CHECK(messages == 1);
        reader.close();
    }

    /// @brief 原生模块用例组：通过 RobotMcapPluginModuleV1 入口加载真实 .dll/.so。
    /// @details module_path 为空时跳过，便于本地只运行宿主用例；CTest 总是传入模块路径。
    ///
    ///          本用例先拿普通文本文件冒充模块：加载必须失败且运行时保持 Created，
    ///          不消耗一次性的 start 机会。再加载真实模块并 stop，事件顺序证明模块服务对象
    ///          先于插件对象销毁（module_service.destroy 在 native.destroy 之前），
    ///          即运行时在卸载模块前销毁了全部由模块创建的对象。
    void test_native_module(
        const std::filesystem::path& root,
        const std::filesystem::path& module_path
    ) {
        if (module_path.empty()) {
            return;
        }
        const auto    directory = test_directory(root, "native-module");
        EventLog      log;
        auto          probe = std::make_shared<Probe>(log);
        PluginRuntime runtime;
        CHECK_OK(runtime.bind_host_service<robot_mcap_test::IProbe>(probe, "IProbe"));

        const auto bogus = directory / "not-a-module.txt";
        {
            std::ofstream file(bogus);
            file << "not a module";
        }
        const Status bogus_status = runtime.load_plugin_module(bogus);
        CHECK(!bogus_status.ok());
        CHECK(runtime.state() == RuntimeState::Created);

        CHECK_OK(runtime.load_plugin_module(module_path));
        CHECK_OK(runtime.start({"native.test"}));
        CHECK(runtime.state() == RuntimeState::Running);
        const RuntimeStopResult stopped = runtime.stop();
        CHECK(stopped.ok());
        check_order(
            log,
            {"native.apply",
             "native.activate",
             "native.stop",
             "native.wait",
             "native.finalize",
             "native.cleanup",
             "module_service.destroy",
             "native.destroy"}
        );
    }

    /// @details 宿主编译的消费者，依赖原生模块提供的 IModuleService。服务对象分配在模块内、
    ///          由宿主 shared_ptr 持有，用来验证跨模块生命周期：消费者释放引用后模块对象才能销毁。
    class ModuleConsumerPlugin final : public IPlugin {
       public:
        explicit ModuleConsumerPlugin(EventLog& log) : log_(log) {
        }

        PluginDescriptor describe() const override {
            PluginDescriptor descriptor;
            descriptor.id = "module_consumer";
            descriptor.
                requires
            = {robot_mcap::require_service<robot_mcap_test::IModuleService>("IModuleService")};
            return descriptor;
        }

        void apply(Context& context, Scope& scope) override {
            service_ = context.require<robot_mcap_test::IModuleService>();
            log_.add("consumer.apply");
            scope.on_cleanup([this] { log_.add("consumer.cleanup"); });
        }

        ~ModuleConsumerPlugin() override {
            log_.add("consumer.destroy");
            service_.reset();
        }

       private:
        EventLog&                                        log_;
        std::shared_ptr<robot_mcap_test::IModuleService> service_;
    };

    /// @brief 跨模块服务生命周期：初始化顺序 native 在前、consumer 在后，关闭按逆序。
    /// @details 关键断言：consumer.cleanup 在 native.cleanup 之前（cleanup 阶段逆依赖顺序）；
    ///          consumer.destroy 在 module_service.destroy
    ///          之前（消费者仍持有服务引用，释放后才销毁模块对象）； module_service.destroy 在
    ///          native.destroy 之前；模块最后才卸载。
    void test_native_module_service_lifetime(
        const std::filesystem::path& root,
        const std::filesystem::path& module_path
    ) {
        if (module_path.empty()) {
            return;
        }
        (void)test_directory(root, "native-service");
        EventLog      log;
        auto          probe = std::make_shared<Probe>(log);
        PluginRuntime runtime;
        CHECK_OK(runtime.bind_host_service<robot_mcap_test::IProbe>(probe, "IProbe"));
        CHECK_OK(runtime.load_plugin_module(module_path));
        CHECK_OK(
            runtime.add_plugin_factory("module_consumer", [&log]() -> std::shared_ptr<IPlugin> {
                return std::make_shared<ModuleConsumerPlugin>(log);
            })
        );
        CHECK_OK(runtime.start({"native.test", "module_consumer"}));
        const RuntimeStopResult stopped = runtime.stop();
        CHECK(stopped.ok());
        check_order(
            log,
            {"native.apply",
             "consumer.apply",
             "native.activate",
             "native.stop",
             "native.wait",
             "native.finalize",
             "consumer.cleanup",
             "native.cleanup",
             "consumer.destroy",
             "module_service.destroy",
             "native.destroy"}
        );
    }

    /// @brief 坏模块报告 ABI 版本 999，必须被拒绝且运行时保持 Created；随后加载好模块仍成功，
    /// @details 证明被拒模块不会污染运行时状态。只有 bad 路径判空，good 路径由 main 保证与 bad
    /// 成对传入。
    void test_native_bad_module(
        const std::filesystem::path& root,
        const std::filesystem::path& bad_module_path,
        const std::filesystem::path& good_module_path
    ) {
        if (bad_module_path.empty()) {
            return;
        }
        (void)test_directory(root, "native-bad-module");
        EventLog      log;
        auto          probe = std::make_shared<Probe>(log);
        PluginRuntime runtime;
        CHECK_OK(runtime.bind_host_service<robot_mcap_test::IProbe>(probe, "IProbe"));
        const Status rejected = runtime.load_plugin_module(bad_module_path);
        CHECK(!rejected.ok());
        CHECK(rejected.detail.find("ABI is invalid") != std::string::npos);
        CHECK(runtime.state() == RuntimeState::Created);

        CHECK_OK(runtime.load_plugin_module(good_module_path));
        CHECK_OK(runtime.start({"native.test"}));
        CHECK(runtime.stop().ok());
    }

    /// @brief 两个运行时加载同一个模块文件，各自持有独立实例；停止第一个不影响第二个。
    /// @details 锁定模块提供的服务和插件对象不跨 runtime 共享。
    void test_native_module_isolation(
        const std::filesystem::path& root,
        const std::filesystem::path& module_path
    ) {
        if (module_path.empty()) {
            return;
        }
        (void)test_directory(root, "native-isolation");
        EventLog      first_log;
        EventLog      second_log;
        auto          first_probe  = std::make_shared<Probe>(first_log);
        auto          second_probe = std::make_shared<Probe>(second_log);
        PluginRuntime first;
        PluginRuntime second;
        CHECK_OK(first.bind_host_service<robot_mcap_test::IProbe>(first_probe, "IProbe"));
        CHECK_OK(second.bind_host_service<robot_mcap_test::IProbe>(second_probe, "IProbe"));
        CHECK_OK(first.load_plugin_module(module_path));
        CHECK_OK(second.load_plugin_module(module_path));
        CHECK_OK(first.start({"native.test"}));
        CHECK_OK(second.start({"native.test"}));
        CHECK(first.state() == RuntimeState::Running);
        CHECK(second.state() == RuntimeState::Running);

        CHECK(first.stop().ok());
        CHECK(first.state() == RuntimeState::Stopped);
        CHECK(second.state() == RuntimeState::Running);
        CHECK(second.stop().ok());
        check_order(
            first_log,
            {"native.apply",
             "native.activate",
             "native.stop",
             "native.wait",
             "native.finalize",
             "native.cleanup",
             "module_service.destroy",
             "native.destroy"}
        );
        check_order(
            second_log,
            {"native.apply",
             "native.activate",
             "native.stop",
             "native.wait",
             "native.finalize",
             "native.cleanup",
             "module_service.destroy",
             "native.destroy"}
        );
    }

}  // namespace

/// @brief 参数：输出根目录、可选的原生测试模块、可选的坏 ABI 模块（CTest 会传入后两者）。
/// @details 用例顺序执行；任一 CHECK 或未捕获异常都会打印并 return 1，剩余用例不再运行。
/// @brief 测试入口。
/// @param argc 参数个数。
/// @param argv 参数数组。
/// @return 成功返回 0，失败返回 1。
int main(int argc, char** argv) {
    try {
        if (argc < 2 || argc > 4) {
            std::cerr << "expected a test output directory and optional plugin modules\n";
            return 1;
        }
        const std::filesystem::path root = argv[1];
        const std::filesystem::path module_path =
            argc >= 3 ? std::filesystem::path(argv[2]) : std::filesystem::path();
        const std::filesystem::path bad_module_path =
            argc >= 4 ? std::filesystem::path(argv[3]) : std::filesystem::path();
        const auto      test_root = root / "plugin_runtime";
        std::error_code error;
        std::filesystem::remove_all(test_root, error);
        std::filesystem::create_directories(test_root);

        test_graph_and_shutdown_order(test_root);
        test_missing_dependency(test_root);
        test_duplicate_provider(test_root);
        test_version_mismatch(test_root);
        test_cycle(test_root);
        test_mid_apply_failure(test_root);
        test_activate_failure(test_root);
        test_threaded_cleanup_barrier(test_root);
        test_cross_instance_isolation(test_root);
        test_optional_dependency(test_root);
        test_descriptor_and_context_errors(test_root);
        test_runtime_lifecycle_errors(test_root);
        test_flow_prechecks_and_postcheck(test_root);
        test_flow_precheck_failures(test_root);
        test_flow_plugin_and_precheck_registration(test_root);
        test_flow_sink_start_failure(test_root);
        test_flow_activation_failure_after_start(test_root);
        test_precheck_registry_edges(test_root);
        test_precheck_reentrancy(test_root);
        test_source_before_flow_and_finalize_submit(test_root);
        test_host_and_creation_errors(test_root);
        test_rollback_thread_and_dependent(test_root);
        test_throwing_stop_and_handle_release(test_root);
        test_core_recording_without_plugins(test_root);
        test_native_module(test_root, module_path);
        test_native_bad_module(test_root, bad_module_path, module_path);
        test_native_module_service_lifetime(test_root, module_path);
        test_native_module_isolation(test_root, module_path);
    } catch (const std::exception& exception) {
        std::cerr << exception.what() << '\n';
        return 1;
    }
    return 0;
}
