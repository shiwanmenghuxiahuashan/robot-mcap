#include "robot_mcap/plugin_runtime.hpp"

#include <memory>
#include <set>
#include <stdexcept>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>

#include "plugin_runtime/dependency_resolution.hpp"
#include "plugin_runtime/descriptor_rules.hpp"
#include "plugin_runtime/native_module.hpp"
#include "plugin_runtime/service_registry.hpp"

/// @file
/// @brief PluginRuntime 的实现：插件创建与校验、依赖排序、apply/activate、四阶段关闭和
///        原生模块卸载。
/// @details 运行时自身不加锁，宿主负责串行化 start()/stop()；插件可以拥有自己的线程，但
///          必须在 stop/wait 阶段停下并被 join。关键顺序：先全部 apply 再全部 activate；
///          关闭按依赖逆序分四阶段执行；插件对象先于原生模块销毁；服务表最后清空。

namespace robot_mcap {
    namespace {

        /// @brief 构造错误 Status。
        /// @param operation 操作名。
        /// @param detail 错误说明。
        /// @return Status。
        Status error(const char* operation, std::string detail) {
            return {operation, {}, std::move(detail)};
        }

    }  // namespace

    /// @brief PluginRuntime 的实现体。
    struct PluginRuntime::Impl {
        /// @brief 一个被选中的插件及其装配状态。
        /// @details descriptor 是副本，Context 持有指向它的指针，Record 放在 unique_ptr 里
        ///          因此地址稳定；scope 在 apply 前创建，applied 在 apply 及提供校验通过后
        ///          置位（关闭路径按 initialized_order 判断，不读它）。
        struct Record {
            std::string              requested_id;     ///< 宿主选择的插件 id。
            std::shared_ptr<IPlugin> plugin;           ///< 插件对象。
            PluginDescriptor         descriptor;       ///< describe() 返回的描述符副本。
            std::unique_ptr<Scope>   scope;            ///< 插件资源作用域。
            std::unique_ptr<Context> context;          ///< 服务注册视图。
            bool                     applied = false;  ///< apply 是否完成。
        };

        /// @brief 服务表；与 RegistrationHandle 共享所有权。
        /// @details 表项撤销后，已取出的 shared_ptr 仍保活服务对象。
        std::shared_ptr<detail::ServiceRegistry> registry =
            std::make_shared<detail::ServiceRegistry>();
        /// @brief 插件 id 到工厂。只允许在 start() 前添加；运行时不清理，因为一次性使用。
        std::unordered_map<std::string, PluginFactory> factories;
        /// @brief 原生模块句柄由运行时持有。
        /// @details 最后一个由它创建的对象销毁后才卸载；插件对象的删除器也持有模块 shared_ptr，
        ///          顺序由 shutdown() 显式保证。
        std::vector<std::shared_ptr<detail::NativeModule>> modules;
        /// @brief 按选择顺序保存所有已创建的插件，包括未成功 apply 的，用于统一销毁。
        std::vector<std::unique_ptr<Record>> records;
        /// @brief 依赖（初始化）顺序中的记录。
        /// @details 关闭和销毁都逆序遍历这个列表；选择顺序不能代替它。创建或校验失败、未进入
        ///          apply 的记录不在其中。
        std::vector<Record*> initialized_order;
        /// @brief 一次性状态机：Created -> Running 或 Stopped。
        /// @details 启动失败直接进入 Stopped，并把失败缓存进 stop_result，之后 stop() 返回
        ///          同一份结果。
        RuntimeState state = RuntimeState::Created;
        /// @brief start() 的失败原因。
        Status start_error;
        /// @brief 停止结果缓存。
        RuntimeStopResult stop_result;
        /// @brief stop 是否已执行过。
        bool stop_called = false;

        /// @brief 执行一次启动。
        /// @param plugin_ids 要启动的插件 id 列表。
        /// @return 成功时为空 Status。
        Status start(const std::vector<std::string>& plugin_ids);
        /// @brief 执行一次停止。
        /// @return 停止结果。
        RuntimeStopResult stop();
        /// @brief 启动失败的统一出口。
        /// @param failure 失败原因。
        /// @param initialized 已初始化的记录。
        /// @return failure。
        Status fail_start(const Status& failure, std::vector<Record*> initialized);
        /// @brief 四阶段关闭并清理。
        /// @param initialized 要关闭的记录。
        /// @return 关闭结果。
        RuntimeStopResult shutdown(const std::vector<Record*>& initialized);
        /// @brief 销毁全部插件对象。
        void destroy_all();
    };

    namespace {

        /// @brief 汇总关闭错误。
        /// @details 第一个错误成为 result.error，全部错误按发生顺序保留；单个动作失败不阻止
        ///          后续动作。
        /// @param result 累积结果。
        /// @param errors 新错误列表。
        void append_cleanup(RuntimeStopResult& result, std::vector<Status> errors) {
            for (auto& status : errors) {
                if (status.ok()) {
                    continue;
                }
                if (result.error.ok()) {
                    result.error = status;
                }
                result.cleanup_errors.push_back(std::move(status));
            }
        }

    }  // namespace

    /// @brief 执行一次启动。
    /// @param plugin_ids 要启动的插件 id 列表。
    /// @return 成功时为空 Status。
    Status PluginRuntime::Impl::start(const std::vector<std::string>& plugin_ids) {
        /// @note 一次性运行时：成功启动、启动失败或已经停止后都不允许再次 start()。
        if (state != RuntimeState::Created) {
            return error("plugin_runtime", "runtime has already been started");
        }

        /// @note 在创建任何插件之前拒绝重复选择，避免同一插件被实例化两次、服务键冲突。
        std::set<std::string> selected;
        for (const auto& id : plugin_ids) {
            if (!selected.insert(id).second) {
                return fail_start(error("plugin_runtime", "duplicate plugin selection: " + id), {});
            }
        }

        try {
            /// @note 创建阶段只做工厂调用、构造、describe()、id 一致性检查和描述符校验；任何
            ///       失败都回滚已创建的记录。
            records.reserve(plugin_ids.size());
            for (const auto& id : plugin_ids) {
                const auto factory = factories.find(id);
                if (factory == factories.end()) {
                    /// @note 未知 id 说明宿主选择与注册不一致；返回的失败会触发回滚。
                    return fail_start(
                        error("plugin_runtime", "plugin factory not found: " + id),
                        {}
                    );
                }
                auto created          = std::make_unique<Record>();
                created->requested_id = id;
                created->plugin       = factory->second();
                if (!created->plugin) {
                    records.push_back(std::move(created));
                    return fail_start(
                        error("plugin_runtime", "plugin factory returned null: " + id),
                        {}
                    );
                }
                /// @note 先放进 records 再做校验，确保 describe() 或校验失败时插件对象仍由
                ///       运行时销毁，且早于原生模块卸载。
                records.push_back(std::move(created));
                Record& record    = *records.back();
                record.descriptor = record.plugin->describe();
                /// @note 工厂注册 id 与 describe() 自报 id 必须一致，否则服务归属和依赖边会
                ///       指向错误的插件。
                if (record.descriptor.id != id) {
                    return fail_start(
                        error(
                            "plugin_runtime",
                            "plugin " + id + " described itself as " + record.descriptor.id
                        ),
                        {}
                    );
                }
                /// @note 描述符结构错误在任何 apply 之前统一拒绝，错误形式一致且可诊断。
                const Status valid = detail::validate_descriptor(record.descriptor);
                if (!valid.ok()) {
                    return fail_start(valid, {});
                }
            }
        } catch (const std::exception& exception) {
            /// @note 构造或 describe() 抛出的异常转换为 Status，并回滚已创建的插件。
            return fail_start(
                error("plugin_runtime", std::string("plugin creation failed: ") + exception.what()),
                {}
            );
        } catch (...) {
            return fail_start(error("plugin_runtime", "plugin creation failed"), {});
        }

        /// @note 排序是描述符和宿主服务的纯函数。插件构造、apply 和 activate 仍由运行时
        ///       负责，解析器不执行任何插件代码。
        std::vector<PluginDescriptor> descriptors;
        descriptors.reserve(records.size());
        for (const auto& record : records) {
            descriptors.push_back(record->descriptor);
        }
        /// @note 快照只包含 start() 前绑定的宿主服务；插件服务此刻还只在描述符里，尚未注册。
        std::vector<detail::ServiceAvailability> host_services;
        for (const auto& snapshot : registry->snapshot()) {
            host_services.push_back(
                {snapshot.service, snapshot.name, snapshot.provider, snapshot.version}
            );
        }
        std::vector<std::size_t> order;
        const Status resolved = detail::resolve_start_order(descriptors, host_services, order);
        if (!resolved.ok()) {
            return fail_start(resolved, {});
        }

        std::vector<Record*> initialized;
        initialized.reserve(records.size());
        for (const std::size_t index : order) {
            auto& record = records[index];
            /// @note 每个插件一个 Scope 和一个 Context；Context 指向 record->descriptor，
            ///       该对象地址在 records 中保持稳定。
            record->scope   = std::make_unique<Scope>();
            record->context = std::unique_ptr<Context>(new Context(registry, record->descriptor));
            /// @note 插件在 apply() 中注册服务和资源；所有资源必须挂到 Scope 或服务句柄，
            ///       否则这次调用失败时没有回滚入口。
            try {
                record->plugin->apply(*record->context, *record->scope);
            } catch (const std::exception& exception) {
                /// @note apply 抛异常前可能已创建线程或注册服务，把该记录也交给关闭流程。
                initialized.push_back(record.get());
                return fail_start(
                    error(
                        "plugin_runtime",
                        "plugin " + record->descriptor.id + " apply failed: " + exception.what()
                    ),
                    initialized
                );
            } catch (...) {
                initialized.push_back(record.get());
                return fail_start(
                    error("plugin_runtime", "plugin " + record->descriptor.id + " apply failed"),
                    initialized
                );
            }
            /// @note 提供者声明的服务必须真的注册成功，依赖者才能开始 apply。只认 provider
            ///       和 version 都匹配的注册：插件可能丢弃句柄，或其他注册占用了同一服务键，
            ///       依赖者不能看到半成品服务。
            for (const auto& provision : record->descriptor.provides) {
                const auto lookup = registry->find(provision.service);
                if (!lookup || lookup->provider != record->descriptor.id ||
                    lookup->version != provision.version) {
                    initialized.push_back(record.get());
                    return fail_start(
                        error(
                            "plugin_runtime",
                            "plugin " + record->descriptor.id +
                                " did not provide declared service: " + provision.name
                        ),
                        initialized
                    );
                }
            }
            record->applied = true;
            /// @note 记录已成功 apply 的插件；后续 activate 失败时这份列表就是回滚范围。
            initialized.push_back(record.get());
        }
        /// @note 保存解析顺序；stop() 和销毁插件对象时都逆序使用它。
        initialized_order = initialized;

        /// @note 所有插件完成 apply 后才进入 activate，数据源只在此后开始生产。activate 失败时
        ///       initialized 已包含全部 apply 过的插件（含尚未 activate 的），关闭阶段统一
        ///       停止，保证 apply 阶段创建的资源也被释放。
        for (const std::size_t index : order) {
            auto& record = records[index];
            try {
                const Status activated = record->plugin->activate();
                if (!activated.ok()) {
                    return fail_start(
                        error(
                            "plugin_runtime",
                            "plugin " + record->descriptor.id +
                                " activate failed: " + activated.operation + ": " + activated.detail
                        ),
                        initialized
                    );
                }
            } catch (const std::exception& exception) {
                return fail_start(
                    error(
                        "plugin_runtime",
                        "plugin " + record->descriptor.id + " activate failed: " + exception.what()
                    ),
                    initialized
                );
            } catch (...) {
                return fail_start(
                    error("plugin_runtime", "plugin " + record->descriptor.id + " activate failed"),
                    initialized
                );
            }
        }

        /// @note 全部 activate 成功后才对外可见 Running；此前任何失败都已进入 Stopped。
        state = RuntimeState::Running;
        return {};
    }

    /// @brief 启动失败的统一出口。
    /// @details 先设置回滚范围，再执行四阶段关闭，最后把失败缓存进 stop_result。
    ///          stop_called=true 让之后显式的 stop() 返回同一份结果，不重复关闭。
    Status
    PluginRuntime::Impl::fail_start(const Status& failure, std::vector<Record*> initialized) {
        initialized_order          = initialized;
        RuntimeStopResult cleanup  = shutdown(initialized);
        start_error                = failure;
        stop_result.error          = failure;
        stop_result.cleanup_errors = std::move(cleanup.cleanup_errors);
        stop_called                = true;
        state                      = RuntimeState::Stopped;
        return failure;
    }

    /// @brief 四阶段关闭并清理。
    /// @details 插件可能漏撤销自己提供的服务；服务对象可能由模块代码实现，必须在模块仍然
    ///          加载时销毁。
    RuntimeStopResult PluginRuntime::Impl::shutdown(const std::vector<Record*>& initialized) {
        RuntimeStopResult result;
        /// @note 四个阶段都逆序执行：先停止生产，再等待在途工作，然后完成写入，最后清理资源和
        ///       注册句柄。阶段不能合并：wait 必须在所有插件的 stop 之后，finalize
        ///       （Recorder::stop 完成写入）必须在所有 wait 之后。逆序保证形成排序边的依赖
        ///       者先关闭：A 依赖 B 且该依赖形成边时 A 后初始化，先停 A 再停 B，A 的线程不会
        ///       访问已经关闭的 B。
        for (auto record = initialized.rbegin(); record != initialized.rend(); ++record) {
            append_cleanup(result, (*record)->scope->run_stop((*record)->descriptor.id));
        }
        for (auto record = initialized.rbegin(); record != initialized.rend(); ++record) {
            append_cleanup(result, (*record)->scope->run_wait((*record)->descriptor.id));
        }
        for (auto record = initialized.rbegin(); record != initialized.rend(); ++record) {
            append_cleanup(result, (*record)->scope->run_finalize((*record)->descriptor.id));
        }
        for (auto record = initialized.rbegin(); record != initialized.rend(); ++record) {
            append_cleanup(result, (*record)->scope->release((*record)->descriptor.id));
        }

        /// @note 插件可能漏撤销自己提供的服务。在销毁插件对象和卸载原生模块之前统一清掉：
        ///       服务对象可能由模块代码实现，必须在模块仍然加载时销毁。
        for (const auto& record : records) {
            registry->revoke_provider(record->descriptor.id);
        }

        /// @note 先销毁插件对象再卸载模块：插件析构可能调用模块内代码，删除器也会调用
        ///       module().destroy。
        destroy_all();

        for (const auto& module : modules) {
            /// @note 卸载失败记入 cleanup_errors，但继续卸载其余模块，尽可能释放资源。
            const Status unloaded = module->unload();
            if (!unloaded.ok()) {
                append_cleanup(result, {unloaded});
            }
        }
        /// @note 清空运行时持有的模块引用；工厂 lambda 仍捕获 NativeModule，最后一个引用释放
        ///       时才执行其析构。此时表里只剩宿主服务，clear() 不影响插件模块。
        modules.clear();
        registry->clear();
        return result;
    }

    /// @brief 销毁全部插件对象。
    /// @details 按初始化顺序的逆序销毁插件。原生插件的删除器持有模块引用，因此
    ///          NativeModule 对象会一直存活到最后一个插件对象销毁。先销毁 initialized_order
    ///          中的插件，再处理未进入 apply 循环的记录（创建或校验失败，或前序失败后跳过）：
    ///          后者没有依赖关系，按创建逆序销毁即可。
    void PluginRuntime::Impl::destroy_all() {
        std::set<Record*> ordered(initialized_order.begin(), initialized_order.end());
        for (auto record = initialized_order.rbegin(); record != initialized_order.rend();
             ++record) {
            (*record)->plugin.reset();
        }
        /// @note records 中不在初始化顺序里的插件没有参与依赖装配，单独逆序销毁。
        for (auto record = records.rbegin(); record != records.rend(); ++record) {
            if (ordered.find(record->get()) == ordered.end()) {
                (*record)->plugin.reset();
            }
        }
        records.clear();
        initialized_order.clear();
    }

    /// @brief 执行一次停止。
    /// @return 停止结果。
    RuntimeStopResult PluginRuntime::Impl::stop() {
        /// @note start() 之前调用 stop() 返回错误但不消费运行时，宿主之后仍可以 start()。
        if (state == RuntimeState::Created) {
            RuntimeStopResult result;
            result.error = error("plugin_runtime", "runtime has not been started");
            return result;
        }
        /// @note 幂等：失败的启动或已完成的停止都返回缓存结果，包括 cleanup_errors。
        if (stop_called) {
            return stop_result;
        }
        std::vector<Record*> initialized = initialized_order;
        if (initialized.empty() && !records.empty()) {
            /// @note 部分初始化失败时的兜底。正常路径总会设置 initialized_order；这里只收集
            ///       已经有 Scope 的记录，避免碰尚未进入 apply 循环的记录。
            initialized.reserve(records.size());
            for (const auto& record : records) {
                if (record->scope) {
                    initialized.push_back(record.get());
                }
            }
        }
        stop_result = shutdown(initialized);
        stop_called = true;
        state       = RuntimeState::Stopped;
        return stop_result;
    }

    /// @brief 构造空的运行时。
    PluginRuntime::PluginRuntime() : impl_(std::make_unique<Impl>()) {
    }

    /// @brief 析构；只有在 Running 时才补一次 stop。
    /// @details 启动失败已完成回滚，Created 表示从未启动。析构吞掉异常，不能向外抛。
    PluginRuntime::~PluginRuntime() {
        if (impl_ && impl_->state == RuntimeState::Running) {
            try {
                impl_->stop();
            } catch (...) {
            }
        }
    }

    /// @brief bind_host_service 的类型擦除实现。
    /// @details 宿主服务只能在 start() 前绑定。provider 固定为 "host"，重复 service 由
    ///          ServiceRegistry 拒绝。参数与返回值见头文件模板声明。
    Status PluginRuntime::bind_host_service_erased(
        std::string           service,
        std::string           name,
        int                   version,
        std::shared_ptr<void> object
    ) {
        if (impl_->state != RuntimeState::Created) {
            return error("plugin_runtime", "host services must be bound before start()");
        }
        return impl_->registry->bind(service, std::move(name), version, "host", std::move(object));
    }

    /// @brief 在 start() 之前按 id 注册工厂。
    /// @details 工厂只能在 Created 阶段添加；空 id、空工厂和重复 id 都在覆盖前拒绝。
    Status PluginRuntime::add_plugin_factory(std::string plugin_id, PluginFactory factory) {
        if (impl_->state != RuntimeState::Created) {
            return error("plugin_runtime", "plugin factories must be added before start()");
        }
        if (plugin_id.empty() || !factory) {
            return error("plugin_runtime", "plugin id and factory are required");
        }
        const auto inserted = impl_->factories.emplace(plugin_id, std::move(factory));
        if (!inserted.second) {
            return error("plugin_runtime", "duplicate plugin factory: " + plugin_id);
        }
        return {};
    }

    /// @brief 加载原生模块并注册它的工厂。
    /// @details 模块句柄保存在 Impl::modules，stop() 时统一卸载；失败时不留下未注册的句柄。
    Status PluginRuntime::load_plugin_module(const std::filesystem::path& module_path) {
        if (impl_->state != RuntimeState::Created) {
            return error("plugin_runtime", "plugin modules must be loaded before start()");
        }
        if (module_path.empty()) {
            return error("plugin_runtime", "plugin module path is empty");
        }

        /// @note 加载、入口点查找和 ABI 校验由 NativeModule 负责。
        auto         native = std::make_shared<detail::NativeModule>(module_path);
        const Status loaded = native->load();
        if (!loaded.ok()) {
            return loaded;
        }
        const std::string plugin_id(native->plugin_id());
        PluginFactory     factory = [native]() -> std::shared_ptr<IPlugin> {
            IPlugin* plugin = native->module().create();
            if (plugin == nullptr) {
                throw std::runtime_error("native plugin create returned null");
            }
            /// @note 删除器持有模块引用，保证 NativeModule 对象活到插件对象销毁之后；实际
            ///       卸载时机由 shutdown() 的 destroy_all -> unload 顺序保证。
            return std::shared_ptr<IPlugin>(plugin, [native](IPlugin* value) {
                native->module().destroy(value);
            });
        };
        const Status added = add_plugin_factory(plugin_id, std::move(factory));
        if (!added.ok()) {
            /// @note 重复 id 时卸载刚加载的模块，不留下来路不明的句柄。
            native->unload();
            return added;
        }
        impl_->modules.push_back(std::move(native));
        return {};
    }

    /// @brief 按依赖顺序启动全部选中插件；参数与返回值见头文件。
    Status PluginRuntime::start(const std::vector<std::string>& plugin_ids) {
        return impl_->start(plugin_ids);
    }

    /// @brief 停止运行时；返回值见头文件。
    RuntimeStopResult PluginRuntime::stop() {
        return impl_->stop();
    }

    /// @brief 返回当前状态。
    RuntimeState PluginRuntime::state() const noexcept {
        return impl_->state;
    }

}  // namespace robot_mcap
