#pragma once

/// @file
/// @brief 原生插件模块句柄。
/// @details 加载、入口点解析和 ABI 校验集中在这里，runtime 只接触验证过的
///          RobotMcapPluginModuleV1。模块必须与宿主使用同一工具链、标准库和头文件：
///          service_id 来自 typeid，IPlugin 的虚表跨模块边界传递。

#include <filesystem>
#include <string_view>

#include "robot_mcap/plugin_runtime.hpp"

namespace robot_mcap::detail {

    /// @brief 拥有一个原生插件模块句柄。
    /// @details load() 负责加载、查找入口点并校验 ABI；unload() 只在模块创建的所有对象都
    ///          销毁后调用。unload() 之后 module() 和 plugin_id() 不再可用：module_ 指向已
    ///          卸载模块的内存。非线程安全，由 PluginRuntime 串行化访问。
    class NativeModule {
       public:
        /// @brief 记录模块路径，不加载。
        /// @param path 模块文件路径。
        explicit NativeModule(std::filesystem::path path);
        /// @brief 析构时若仍加载则尝试卸载。
        ~NativeModule();

        NativeModule(const NativeModule&)            = delete;
        NativeModule& operator=(const NativeModule&) = delete;

        /// @brief 加载动态库、解析入口点并校验 ABI。
        /// @details 成功后 module() 才可用；重复调用返回错误，不覆盖已有句柄。
        /// @return 成功时为空 Status。
        Status load();
        /// @brief 卸载模块。
        /// @details 未加载时返回成功；卸载失败返回 Status 并保留句柄，析构函数会再试一次。
        /// @return 成功时为空 Status。
        Status unload() noexcept;

        /// @brief 返回已校验的模块入口。
        /// @pre load() 成功且尚未 unload()。
        /// @warning noexcept 且不做空检查，误用是 UB。
        /// @return 模块入口结构。
        const RobotMcapPluginModuleV1& module() const noexcept {
            return *module_;
        }
        /// @brief 返回模块声明的 id。
        /// @details load() 成功前返回空；load() 成功后返回模块声明的 id。视图指向模块内存，
        ///          生命周期随 unload() 结束。
        /// @pre load() 成功且尚未 unload()。
        /// @return 插件 id 视图。
        std::string_view plugin_id() const noexcept;
        /// @brief 返回构造时记录的路径。
        /// @details 只用于错误消息和诊断。
        /// @return 模块路径。
        const std::filesystem::path& path() const noexcept {
            return path_;
        }

       private:
        void* handle_ = nullptr;  ///< OS 句柄（HMODULE 或 dlopen 返回值）。
        const RobotMcapPluginModuleV1* module_ = nullptr;  ///< 指向已加载模块的数据。
        std::filesystem::path          path_;              ///< 构造时记录的路径。
    };

}  // namespace robot_mcap::detail
