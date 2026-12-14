#include "plugin_runtime/native_module.hpp"

#include <string_view>
#include <utility>

#ifdef _WIN32
#define NOMINMAX
#include <windows.h>
#else
#include <dlfcn.h>
#endif

// NativeModule 的实现：按平台加载动态库、解析入口点并校验 ABI。模块句柄和
// 模块数据指针成对维护；任何校验失败都先卸载，不把半加载状态留给调用方。

namespace robot_mcap::detail {
    namespace {

        // 加载失败的 Status 带上模块路径，宿主日志据此定位是哪个 .dll/.so。
        Status load_error(const std::filesystem::path& path, const char* detail) {
            return {"load_plugin", path, detail};
        }

    }  // namespace

    NativeModule::NativeModule(std::filesystem::path path) : path_(std::move(path)) {
    }

    // 析构兜底卸载。此处无法报告失败，模块可能保持加载到进程退出；正常路径由
    // PluginRuntime::shutdown 显式 unload()。
    NativeModule::~NativeModule() {
        if (handle_ != nullptr) {
            unload();
        }
    }

    Status NativeModule::load() {
        // 重复加载会覆盖 handle_ 并泄漏原句柄，直接拒绝。
        if (handle_ != nullptr) {
            return load_error(path_, "module is already loaded");
        }
#ifdef _WIN32
        // 宽字符 API，避免 ANSI 代码页无法表达路径中的字符。
        handle_ = LoadLibraryW(path_.c_str());
        if (handle_ == nullptr) {
            return load_error(path_, "LoadLibrary failed");
        }
        const auto entry = reinterpret_cast<RobotMcapPluginModuleV1Function>(
            GetProcAddress(static_cast<HMODULE>(handle_), kPluginModuleEntryPoint)
        );
#else
        // RTLD_NOW 让未解析符号在加载期失败；RTLD_LOCAL 防止不同插件的符号互相插入。
        handle_ = dlopen(path_.c_str(), RTLD_NOW | RTLD_LOCAL);
        if (handle_ == nullptr) {
            const char* detail = dlerror();
            return load_error(path_, detail ? detail : "dlopen failed");
        }
        const auto entry = reinterpret_cast<RobotMcapPluginModuleV1Function>(
            dlsym(handle_, kPluginModuleEntryPoint)
        );
#endif
        // 入口点缺失时先卸载，不留下半加载状态。
        if (entry == nullptr) {
            unload();
            return load_error(path_, "plugin module entry point is missing");
        }
        // 只接受精确匹配的 ABI 版本：结构布局可能随版本变化，用 >= 比较会让宿主
        // 按未知布局读取新模块。plugin_id 和两个函数指针也必须齐全，否则运行时
        // 既无法识别也无法销毁插件对象。
        const RobotMcapPluginModuleV1* module = entry();
        if (module == nullptr || module->abi_version != kPluginModuleAbiVersion ||
            module->plugin_id == nullptr || module->plugin_id[0] == '\0' ||
            module->create == nullptr || module->destroy == nullptr) {
            unload();
            return load_error(path_, "plugin module ABI is invalid");
        }
        module_ = module;
        return {};
    }

    Status NativeModule::unload() noexcept {
        if (handle_ == nullptr) {
            return {};
        }
        // 失败时不清空 handle_：调用方可以重试，析构函数也会再试一次。
#ifdef _WIN32
        if (!FreeLibrary(static_cast<HMODULE>(handle_))) {
            return {"unload_plugin", path_, "FreeLibrary failed"};
        }
#else
        if (dlclose(handle_) != 0) {
            const char* detail = dlerror();
            return {"unload_plugin", path_, detail ? detail : "dlclose failed"};
        }
#endif
        handle_ = nullptr;
        return {};
    }

    // 前置条件：load() 成功且未 unload()；unload() 后 module_ 悬空，这里不做检查。
    std::string_view NativeModule::plugin_id() const noexcept {
        if (module_ == nullptr || module_->plugin_id == nullptr) {
            return {};
        }
        return module_->plugin_id;
    }

}  // namespace robot_mcap::detail
