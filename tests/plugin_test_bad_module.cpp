/// @file
/// @brief 故意声明不支持 ABI 版本的测试模块（版本 999）。
/// @details 用于验证 native_module 在调用 create 之前就拒绝并立即卸载。
///          plugin_runtime_test 还用它确认拒绝一个坏模块不会污染同一 runtime 后续加载的
///          好模块。

#include "robot_mcap/plugin_runtime.hpp"

/// @brief 故意报告不支持的 ABI 版本，让运行时在调用 create 之前拒绝。
/// @details create 返回空指针，即使被误调用也不会产生对象；真正的拒绝点必须位于
///          native_module 的 ABI 检查，否则测试会因空插件崩溃而不是得到加载错误。入口符号名
///          固定为 robot_mcap_plugin_module_v1，非 Windows 平台必须显式导出默认可见性，否则
///          加载器会报入口缺失而不是 ABI 错误。
extern "C" {
#ifdef _WIN32
__declspec(dllexport)
#else
__attribute__((visibility("default")))
#endif
const robot_mcap::RobotMcapPluginModuleV1* robot_mcap_plugin_module_v1() {
    static const robot_mcap::RobotMcapPluginModuleV1 module{
        999,
        "bad.abi",
        []() -> robot_mcap::IPlugin* { return nullptr; },
        [](robot_mcap::IPlugin*) {},
    };
    return &module;
}
}
