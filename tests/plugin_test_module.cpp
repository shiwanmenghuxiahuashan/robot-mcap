/// @file
/// @brief 正常工作的原生测试模块，编译为共享库由 plugin_runtime_test 动态加载。
/// @details 它提供一个服务并注册 stop/wait/finalize/cleanup 四个关闭阶段回调，把生命周期
///          事件写进宿主探针，用来验证 Scope 的固定关闭阶段和模块内对象的销毁顺序。模块创建
///          的对象必须由模块代码销毁：服务实现由模块析构，插件由 destroy 指针删除。

#include <memory>

#include "plugin_test_support.hpp"
#include "robot_mcap/plugin_runtime.hpp"

namespace {

    /// @brief 模块内创建的服务实现。
    /// @details ping 与析构都记录到探针，测试据此确认服务在宿主侧消费者销毁之后、模块卸载
    ///          之前析构。
    class ModuleService final : public robot_mcap_test::IModuleService {
       public:
        explicit ModuleService(std::shared_ptr<robot_mcap_test::IProbe> probe)
            : probe_(std::move(probe)) {
        }

        void ping() const override {
            probe_->record("module_service.ping");
        }

        ~ModuleService() override {
            probe_->record("module_service.destroy");
        }

       private:
        std::shared_ptr<robot_mcap_test::IProbe> probe_;
    };

    /// @brief 测试插件：require 宿主 IProbe，provide 模块 IModuleService。
    /// @details apply 记录事件、注册四个关闭阶段回调并交出服务注册句柄。
    class NativeTestPlugin final : public robot_mcap::IPlugin {
       public:
        robot_mcap::PluginDescriptor describe() const override {
            robot_mcap::PluginDescriptor descriptor;
            descriptor.id = "native.test";
            /// @note 依赖宿主服务、提供模块服务，用来覆盖跨边界服务的绑定与回收。
            descriptor.
                requires
            = {robot_mcap::require_service<robot_mcap_test::IProbe>("IProbe")};
            descriptor.provides = {
                robot_mcap::provide_service<robot_mcap_test::IModuleService>("IModuleService")
            };
            return descriptor;
        }

        void apply(robot_mcap::Context& context, robot_mcap::Scope& scope) override {
            probe_ = context.require<robot_mcap_test::IProbe>();
            probe_->record("native.apply");
            /// @note 回调顺序由 runtime 的关闭阶段决定，与注册顺序无关；同一阶段内部才按
            ///       注册逆序执行。
            scope.on_stop([this] { probe_->record("native.stop"); });
            scope.on_wait([this] { probe_->record("native.wait"); });
            scope.on_finalize([this] { probe_->record("native.finalize"); });
            scope.on_cleanup([this] { probe_->record("native.cleanup"); });
            /// @note 注册句柄必须交给 Scope；就地销毁会立即撤销服务，导致后续供给校验失败。
            scope.own(context.provide<robot_mcap_test::IModuleService>(
                std::make_shared<ModuleService>(probe_)
            ));
        }

        robot_mcap::Status activate() override {
            /// @note 能走到这里说明所有 required 服务已就绪且提供者已激活。
            probe_->record("native.activate");
            return {};
        }

        ~NativeTestPlugin() override {
            /// @note 前序插件失败时 apply 可能没有运行，probe_ 为空；析构仍会被调用。
            if (probe_) {
                probe_->record("native.destroy");
            }
        }

       private:
        std::shared_ptr<robot_mcap_test::IProbe> probe_;
    };

}  // namespace

/// @brief 固定入口名和 ABI 版本。
/// @details create/destroy 必须配对，runtime 用 destroy 销毁本模块创建的对象，保证删除代码在
///          模块卸载前执行。
extern "C" {
#ifdef _WIN32
__declspec(dllexport)
#else
__attribute__((visibility("default")))
#endif
const robot_mcap::RobotMcapPluginModuleV1* robot_mcap_plugin_module_v1() {
    static const robot_mcap::RobotMcapPluginModuleV1 module{
        robot_mcap::kPluginModuleAbiVersion,
        "native.test",
        []() -> robot_mcap::IPlugin* { return new NativeTestPlugin(); },
        [](robot_mcap::IPlugin* plugin) { delete plugin; },
    };
    return &module;
}
}
