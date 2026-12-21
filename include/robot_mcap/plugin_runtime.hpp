#pragma once

/// @file
/// @brief 插件宿主：服务注册、描述符校验、依赖排序、四阶段关闭和原生模块生命周期。
/// @details 它不认识录制、会话或 MCAP；宿主通过 bind_host_service() 注入能力，通过工厂或
///          load_plugin_module() 提供插件。实现位于 src/plugin_runtime/。运行时本身不加锁，
///          宿主必须串行化 start()/stop() 和注册调用；插件可以拥有自己的线程，但只能通过
///          Scope 回调参与关闭顺序。

#include <cstdint>
#include <filesystem>
#include <functional>
#include <memory>
#include <string>
#include <typeinfo>
#include <utility>
#include <vector>

#include "robot_mcap/types.hpp"

namespace robot_mcap {

    class Context;
    class PluginRuntime;
    class Scope;

    namespace detail {
        class ServiceRegistry;
    }

    /// @brief 服务标识由 typeid(T).name() 派生。
    /// @details 原生模块必须与宿主使用同一工具链、标准库和头文件，否则同一个类型可能得到不同
    ///          的名字。
    /// @tparam T 服务接口类型。
    /// @return 服务标识字符串。
    template <typename T>
    std::string service_id() {
        return typeid(T).name();
    }

    /// @brief 插件声明的依赖。
    struct ServiceRequirement {
        std::string service;  ///< service_id<T>()。
        std::string name;     ///< 诊断用的可读名称。
        /// @brief 可接受的最低版本。
        /// @details 必需依赖缺失或版本不足会在 start() 解析阶段被拒绝；可选依赖则视为不可用，
        ///          不阻止启动。
        int min_version = 1;
        /// @brief 为 true 时，服务缺失或版本不足不阻止启动，find<T>() 返回 nullptr。
        bool optional = false;
    };

    /// @brief 插件声明的提供。
    struct ServiceProvision {
        std::string service;  ///< service_id<T>()。
        std::string name;     ///< 诊断用的可读名称。
        /// @brief 插件实际注册的版本必须与这里一致，否则 apply() 后的校验失败并回滚。
        int version = 1;
    };

    /// @brief 构造一条必需或可选的服务依赖。
    /// @tparam T 服务接口类型。
    /// @param name 诊断用名称。
    /// @param min_version 最低版本。
    /// @param optional 是否可选。
    /// @return 服务依赖描述。
    template <typename T>
    ServiceRequirement
    require_service(std::string name, int min_version = 1, bool optional = false) {
        return {service_id<T>(), std::move(name), min_version, optional};
    }

    /// @brief 构造一条服务提供声明。
    /// @tparam T 服务接口类型。
    /// @param name 诊断用名称。
    /// @param version 提供版本。
    /// @return 服务提供描述。
    template <typename T>
    ServiceProvision provide_service(std::string name, int version = 1) {
        return {service_id<T>(), std::move(name), version};
    }

    /// @brief 插件的静态描述。
    /// @details id 必须与工厂注册或原生模块报告的 id 一致；requires 和 provides 内不允许重复
    ///          服务，空 id、空服务名或非正版本都会被拒绝。
    struct PluginDescriptor {
        std::string id;  ///< 插件 id。
        std::vector<ServiceRequirement>
            requires;                            ///< 依赖的服务。
        std::vector<ServiceProvision> provides;  ///< 提供的服务。
    };

    /// @brief RAII 注册句柄。
    /// @details reset() 最多撤销一次；析构时若仍有效则撤销；移动转移所有权。撤销动作抛出的
    ///          异常被忽略，因为可能发生在析构路径。
    class RegistrationHandle {
       public:
        /// @brief 构造空句柄。
        RegistrationHandle() noexcept = default;
        /// @brief 用撤销回调构造句柄。
        /// @param revoke 撤销动作；句柄析构或 reset() 时调用。
        explicit RegistrationHandle(std::function<void()> revoke);
        /// @brief 析构时若仍有效则撤销。
        ~RegistrationHandle();

        /// @brief 移动构造，转移所有权。
        /// @param other 被移动的句柄。
        RegistrationHandle(RegistrationHandle&& other) noexcept;
        /// @brief 移动赋值，转移所有权。
        /// @param other 被移动的句柄。
        /// @return 自身引用。
        RegistrationHandle& operator=(RegistrationHandle&& other) noexcept;
        RegistrationHandle(const RegistrationHandle&)            = delete;
        RegistrationHandle& operator=(const RegistrationHandle&) = delete;

        /// @brief 撤销注册（最多一次）。
        void reset() noexcept;
        /// @brief 查询句柄是否有效。
        /// @return 为 true 表示注册仍然有效（未被 reset，也未被移动走）。
        explicit operator bool() const noexcept;

       private:
        struct State;
        std::shared_ptr<State> state_;  ///< 共享状态；为空表示句柄无效。
    };

    /// @brief 每个插件的资源作用域。
    /// @details apply() 在这里登记 stop、wait、finalize 和 cleanup 动作，并通过 own() 交出
    ///          注册句柄。关闭时四个阶段按初始化逆序在整个运行时上依次执行：先全部 stop
    ///          （停止生产者），再全部 wait（等待在途工作），再全部 finalize（完成写入），
    ///          最后全部 cleanup 和注册句柄。
    ///          回调运行时不持有锁；异常被收集后其余动作照常执行。插件在 activate() 之前被
    ///          回滚时这些动作也必须安全：apply 阶段创建的线程应放进 stop/wait，而不是
    ///          finalize。
    class Scope {
       public:
        Scope();
        ~Scope();
        Scope(const Scope&)            = delete;
        Scope& operator=(const Scope&) = delete;

        /// @brief 停止生产（停止接收、关闭订阅）。apply 回滚时也会执行。
        /// @param action 停止动作。
        void on_stop(std::function<void()> action);
        /// @brief 等待在途工作结束，例如 join 线程或排空内部队列。
        /// @param action 等待动作。
        void on_wait(std::function<void()> action);
        /// @brief 完成剩余写入。
        /// @details 正常关闭和 apply 之后的回滚都会执行；activate() 之前被回滚时它同样会运行，
        ///          所以动作必须不依赖插件已经激活。
        /// @param action finalize 动作。
        void on_finalize(std::function<void()> action);
        /// @brief 接管一个注册；它在 release 阶段被撤销。
        /// @param handle 注册句柄。
        void own(RegistrationHandle handle);
        /// @brief 释放其余资源。在该插件的注册句柄撤销之前执行。
        /// @param action 清理动作。
        void on_cleanup(std::function<void()> action);

        /// @brief 运行 stop 阶段。
        /// @details 由 PluginRuntime 调用。每个阶段只运行一次，动作按登记逆序执行；错误通过
        ///          返回值收集，其余动作仍会运行。
        /// @param plugin_id 插件 id，用于错误归属。
        /// @return 本阶段收集到的错误。
        std::vector<Status> run_stop(const std::string& plugin_id);
        /// @brief 运行 wait 阶段。
        /// @param plugin_id 插件 id。
        /// @return 本阶段收集到的错误。
        std::vector<Status> run_wait(const std::string& plugin_id);
        /// @brief 运行 finalize 阶段。
        /// @param plugin_id 插件 id。
        /// @return 本阶段收集到的错误。
        std::vector<Status> run_finalize(const std::string& plugin_id);
        /// @brief 运行 release 阶段。
        /// @param plugin_id 插件 id。
        /// @return 本阶段收集到的错误。
        std::vector<Status> release(const std::string& plugin_id);

       private:
        struct Impl;
        std::unique_ptr<Impl> impl_;  ///< 实现体。
    };

    /// @brief 装配期间的服务注册表视图。
    /// @details 插件只能 require/find 描述符声明的服务，只能 provide 描述符声明的服务。
    ///          服务身份是 service_id<T>() 返回的字符串（typeid 名字），所以原生模块必须使用
    ///          匹配的头文件和工具链。provide 时显式给出接口类型：context.provide<IBase>(ptr)，
    ///          不要传派生指针。apply() 返回后不得继续持有 Context。
    class Context {
       public:
        Context(const Context&)            = delete;
        Context& operator=(const Context&) = delete;

        /// @brief 取得必需的依赖服务。
        /// @details 缺失、未在描述符声明或版本低于 min_version 时抛异常。
        /// @tparam T 服务接口类型。
        /// @return 服务对象。
        template <typename T>
        std::shared_ptr<T> require() {
            return std::static_pointer_cast<T>(require_erased(service_id<T>()));
        }

        /// @brief 查询可选依赖服务。
        /// @details 未注册时返回 nullptr；可选依赖版本不足时返回 nullptr，必需依赖版本不足时
        ///          抛异常。未在描述符声明同样抛异常。
        /// @tparam T 服务接口类型。
        /// @return 服务对象或 nullptr。
        template <typename T>
        std::shared_ptr<T> find() {
            return std::static_pointer_cast<T>(find_erased(service_id<T>()));
        }

        /// @brief 注册一个提供的服务。
        /// @details 返回的句柄必须由插件的 Scope 持有：scope.own(handle)。丢弃句柄会立即撤销
        ///          服务并导致提供的服务校验失败；放进长生命周期的全局状态会超出运行时的回滚
        ///          契约。未在描述符声明或对象为空时抛异常。
        /// @tparam T 服务接口类型。
        /// @param service 服务对象。
        /// @return 注册句柄。
        template <typename T>
        RegistrationHandle provide(std::shared_ptr<T> service) {
            return provide_erased(
                service_id<T>(),
                std::static_pointer_cast<void>(std::move(service))
            );
        }

        /// @brief 返回本插件的描述符，引用只在 apply() 期间有效。
        /// @return 插件描述符。
        const PluginDescriptor& descriptor() const noexcept {
            return *descriptor_;
        }

       private:
        friend class PluginRuntime;
        /// @brief 由 PluginRuntime 构造上下文视图。
        /// @param registry 服务注册表。
        /// @param descriptor 本插件的描述符。
        Context(
            std::shared_ptr<detail::ServiceRegistry> registry,
            const PluginDescriptor&                  descriptor
        )
            : registry_(std::move(registry)), descriptor_(&descriptor) {
        }

        /// @brief 按服务标识取得必需服务。
        /// @param service 服务标识。
        /// @return 类型擦除后的服务对象。
        std::shared_ptr<void> require_erased(const std::string& service);
        /// @brief 按服务标识查找可选服务。
        /// @param service 服务标识。
        /// @return 类型擦除后的服务对象或 nullptr。
        std::shared_ptr<void> find_erased(const std::string& service);
        /// @brief 按服务标识注册提供的服务。
        /// @param service 服务标识。
        /// @param object 类型擦除后的服务对象。
        /// @return 注册句柄。
        RegistrationHandle provide_erased(const std::string& service, std::shared_ptr<void> object);

        std::shared_ptr<detail::ServiceRegistry> registry_;  ///< 服务注册表。
        const PluginDescriptor* descriptor_;  ///< 本插件的描述符；只在 apply() 期间有效。
    };

    /// @brief 插件接口。
    class IPlugin {
       public:
        virtual ~IPlugin() = default;

        /// @brief 返回插件描述符。
        /// @return 插件描述符。
        virtual PluginDescriptor describe() const = 0;
        /// @brief 注册服务和资源。
        /// @details 这里创建的一切都必须由 Scope 或服务注册句柄持有，以便之后失败时能回滚。
        ///          describe() 和 apply() 用抛异常报告失败，运行时按插件捕获并回滚。apply()
        ///          返回后插件不得继续持有 Context。
        /// @param context 服务注册视图。
        /// @param scope 资源作用域。
        virtual void apply(Context& context, Scope& scope) = 0;
        /// @brief 启动插件。
        /// @details 启动分两阶段：先按依赖顺序让所有选中的插件 apply（每个提供者声明的服务在
        ///          任何依赖者 apply 之前校验），再按同一顺序 activate。一个插件的 activate 只在
        ///          与之形成依赖边的提供者激活成功后运行。数据源在这里注册通道并开始生产，录制
        ///          流程在这里启动核心。失败时运行时回滚，绝不返回成功结果。
        /// @return 成功时为空 Status。
        virtual Status activate() {
            return {};
        }
    };

    /// @brief 插件工厂。
    /// @details shared_ptr 保证原生插件的对象由模块内的代码销毁（删除器同时持有模块引用）。
    using PluginFactory = std::function<std::shared_ptr<IPlugin>()>;

    /// @brief 运行时状态。
    enum class RuntimeState {
        Created,  ///< 只接受注册调用和 start()。
        Running,  ///< 全部插件已激活。
        Stopped   ///< 终态。
    };

    /// @brief 一次运行时停止的结果。
    struct RuntimeStopResult {
        /// @brief 运行时报告的第一个失败。
        /// @details 正常停止时是关闭阶段的首个错误，启动失败时是缓存的启动错误。
        Status error;
        /// @brief 清理阶段收集到的全部失败；正常 stop 时 error 是其中第一条。
        std::vector<Status> cleanup_errors;

        /// @brief 是否没有错误。
        /// @return error.ok() 且 cleanup_errors 为空。
        bool ok() const noexcept {
            return error.ok() && cleanup_errors.empty();
        }
    };

    /// @brief 原生插件模块的稳定 C 入口。
    /// @details 模块必须与宿主使用同一工具链和头文件构建；运行时让模块保持加载，直到它创建的
    ///          所有对象销毁。
    struct RobotMcapPluginModuleV1 {
        std::uint32_t abi_version;  ///< ABI 版本。
        const char*   plugin_id;    ///< 插件 id。
        /// @brief 创建插件对象；返回 nullptr 视为失败。
        IPlugin* (*create)();
        /// @brief 销毁 create 返回的对象；destroy 必须能销毁 create 返回的对象。
        void (*destroy)(IPlugin*);
    };
    /// @brief 模块入口函数类型。
    using RobotMcapPluginModuleV1Function = const RobotMcapPluginModuleV1* (*)();
    /// @brief 当前 ABI 版本。
    /// @details 修改结构体布局或语义时必须递增版本并更换符号名。
    inline constexpr std::uint32_t kPluginModuleAbiVersion = 1;
    /// @brief 模块入口点符号名。
    inline constexpr const char* kPluginModuleEntryPoint = "robot_mcap_plugin_module_v1";

    /// @brief 插件运行时。
    /// @details 一个录制实例对应一个运行时。非线程安全：宿主负责串行化 start()、stop() 以及
    ///          工厂和服务注册。插件可以拥有自己的线程。宿主服务和工厂必须在 start() 之前
    ///          注册。解析阶段在任何 apply() 之前拒绝缺少必需依赖、重复提供者、版本不匹配和
    ///          循环依赖。运行时是一次性的：start() 失败或 stop() 完成后进入终态，之后的
    ///          start() 返回错误；start() 之前调用 stop() 返回错误，但不消耗运行时。原生模块
    ///          必须与宿主使用同一工具链、标准库和头文件；模块保持加载，直到它创建的所有
    ///          对象销毁。
    class PluginRuntime {
       public:
        /// @brief 构造空的运行时。
        PluginRuntime();
        /// @brief 析构；Running 状态下会先自动 stop()，异常被忽略。
        /// @details 仍加载的原生模块随后卸载。
        ~PluginRuntime();
        /// @brief 运行时不可拷贝。
        PluginRuntime(const PluginRuntime&) = delete;
        /// @brief 运行时不可拷贝赋值。
        PluginRuntime& operator=(const PluginRuntime&) = delete;

        /// @brief 在 start() 之前注册宿主服务。
        /// @details 名称为空、对象为空、版本非正或同一服务重复注册都返回错误。宿主服务和插件
        ///          服务在同一张表里，插件不能覆盖宿主服务。
        /// @tparam T 服务接口类型。
        /// @param service 服务对象。
        /// @param name 诊断用名称。
        /// @param version 服务版本。
        /// @return 成功时为空 Status。
        template <typename T>
        Status bind_host_service(std::shared_ptr<T> service, std::string name, int version = 1) {
            return bind_host_service_erased(
                service_id<T>(),
                std::move(name),
                version,
                std::static_pointer_cast<void>(std::move(service))
            );
        }

        /// @brief 在 start() 之前按 id 注册工厂。
        /// @details id 为空、工厂为空或 id 重复返回错误；describe().id 必须与这里注册的 id
        ///          一致。
        /// @param plugin_id 插件 id。
        /// @param factory 插件工厂。
        /// @return 成功时为空 Status。
        Status add_plugin_factory(std::string plugin_id, PluginFactory factory);
        /// @brief 在 start() 之前加载原生模块并注册它的工厂。
        /// @details 立即加载、查找入口点并校验 ABI。路径为空或校验失败返回错误；成功后模块
        ///          保持加载，直到运行时停止或销毁。
        /// @param module_path 模块路径。
        /// @return 成功时为空 Status。
        Status load_plugin_module(const std::filesystem::path& module_path);

        /// @brief 按依赖顺序启动全部选中插件。
        /// @details 解析插件列表（拒绝重复 id）、校验宿主和插件服务、按依赖顺序初始化，再激活。
        ///          失败时回滚已初始化的插件并进入 Stopped；之后 stop() 返回缓存的失败。
        /// @param plugin_ids 要启动的插件 id 列表。
        /// @return 成功时为空 Status。
        Status start(const std::vector<std::string>& plugin_ids);
        /// @brief 停止运行时。
        /// @details 按初始化逆序执行 stop、wait、finalize、release 四个阶段，撤销遗留服务，
        ///          销毁插件并卸载原生模块。停止完成后再次调用返回同一结果。
        /// @return 停止结果。
        RuntimeStopResult stop();

        /// @brief 返回当前状态。
        /// @return Running 时全部插件已激活。
        RuntimeState state() const noexcept;

       private:
        /// @brief bind_host_service 的类型擦除实现。
        /// @param service 服务标识。
        /// @param name 诊断用名称。
        /// @param version 服务版本。
        /// @param object 类型擦除后的服务对象。
        /// @return 成功时为空 Status。
        Status bind_host_service_erased(
            std::string           service,
            std::string           name,
            int                   version,
            std::shared_ptr<void> object
        );

        struct Impl;
        std::unique_ptr<Impl> impl_;  ///< 实现体。
    };

}  // namespace robot_mcap
