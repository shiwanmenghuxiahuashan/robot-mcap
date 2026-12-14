#pragma once

#include <filesystem>
#include <string_view>

#include "robot_mcap/plugin_runtime.hpp"

// 原生插件模块句柄。加载、入口点解析和 ABI 校验集中在这里，runtime 只接触
// 验证过的 RobotMcapPluginModuleV1。模块必须与宿主使用同一工具链、标准库和
// 头文件：service_id 来自 typeid，IPlugin 的虚表跨模块边界传递。

namespace robot_mcap::detail {

    // 拥有一个原生插件模块句柄。load() 负责加载、查找入口点并校验 ABI；
    // unload() 只在模块创建的所有对象都销毁后调用。unload() 之后 module() 和
    // plugin_id() 不再可用：module_ 指向已卸载模块的内存。非线程安全，
    // 由 PluginRuntime 串行化访问。
    class NativeModule {
       public:
        explicit NativeModule(std::filesystem::path path);
        ~NativeModule();

        NativeModule(const NativeModule&)            = delete;
        NativeModule& operator=(const NativeModule&) = delete;

        // 加载动态库、解析入口点并校验 ABI。成功后 module() 才可用；重复调用返回
        // 错误，不覆盖已有句柄。
        Status load();
        // 卸载模块。未加载时返回成功；卸载失败返回 Status 并保留句柄，析构函数会
        // 再试一次。
        Status unload() noexcept;

        // 前置条件：load() 成功且尚未 unload()。noexcept 且不做空检查，误用是 UB。
        const RobotMcapPluginModuleV1& module() const noexcept {
            return *module_;
        }
        // load() 成功时返回模块声明的 id，否则返回空。视图指向模块内存，
        // 生命周期随 unload() 结束。
        std::string_view plugin_id() const noexcept;
        // 构造时记录的路径，只用于错误消息和诊断。
        const std::filesystem::path& path() const noexcept {
            return path_;
        }

       private:
        void*                          handle_ = nullptr;  // OS 句柄（HMODULE 或 dlopen 返回值）。
        const RobotMcapPluginModuleV1* module_ = nullptr;  // 指向已加载模块的数据。
        std::filesystem::path          path_;
    };

}  // namespace robot_mcap::detail
