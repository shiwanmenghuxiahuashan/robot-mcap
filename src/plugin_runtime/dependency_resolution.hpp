#pragma once

#include <cstddef>
#include <string>
#include <vector>

#include "robot_mcap/plugin_runtime.hpp"

/// @file
/// @brief 依赖解析：把描述符和宿主服务表变成插件初始化顺序。
/// @details 本文件不构造插件、不执行插件代码，排序结果只依赖输入顺序，因此可以独立测试。
///          调用方是 PluginRuntime::start()，解析错误统一以 operation "plugin_runtime"
///          返回。
namespace robot_mcap::detail {

    /// @brief 插件初始化之前就已经可用的服务，通常由宿主绑定。
    /// @details 这里只保留排序需要的元数据，实际对象留在 ServiceRegistry。
    struct ServiceAvailability {
        std::string service;      ///< 服务标识。
        std::string name;         ///< 诊断用名称。
        std::string provider;     ///< 提供者 id。
        int         version = 0;  ///< 服务版本。
    };

    /// @brief 纯依赖解析：校验插件提供者和依赖，返回描述符下标组成的初始化顺序。
    /// @details 它不构造插件，也不执行插件代码，因此排序规则可以单独检查。返回错误时不得
    ///          使用 order：循环检测路径会留下已排序的前缀，调用方必须先检查 Status。
    /// @param descriptors 插件描述符列表。
    /// @param host_services 宿主已绑定的服务。
    /// @param order 成功时写入初始化顺序。
    /// @return 成功时为空 Status。
    Status resolve_start_order(
        const std::vector<PluginDescriptor>&    descriptors,
        const std::vector<ServiceAvailability>& host_services,
        std::vector<std::size_t>&               order
    );

}  // namespace robot_mcap::detail
