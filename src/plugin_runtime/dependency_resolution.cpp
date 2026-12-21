#include "plugin_runtime/dependency_resolution.hpp"

#include <string>
#include <unordered_map>
#include <utility>
#include <vector>

/// @file
/// @brief resolve_start_order 的实现：构造服务提供者表、连边、做稳定拓扑排序。
/// @details 纯函数，错误以 Status 返回；成功时 order 恰好包含全部插件下标各一次。

namespace robot_mcap::detail {
    namespace {

        /// @brief 所有解析错误使用同一个 operation，宿主可以按来源过滤诊断。
        /// @param detail 错误说明。
        /// @return 错误 Status。
        Status error(std::string detail) {
            return {"plugin_runtime", {}, std::move(detail)};
        }

        /// @brief 服务提供者。
        /// @details name 是服务名（当前未读取），provider 是宿主 "host" 或插件 id，version
        ///          用于最低版本比较。
        struct Provider {
            std::string name;               ///< 服务名，当前未读取。
            std::string provider;           ///< 宿主 "host" 或插件 id。
            int         version      = 0;   ///< 用于最低版本比较。
            int         plugin_index = -1;  ///< -1 表示宿主服务。
        };

    }  // namespace

    /// @brief 纯依赖解析：校验插件提供者和依赖，返回描述符下标组成的初始化顺序。
    /// @details 返回错误时不得使用 order：循环检测路径会留下已排序的前缀。
    Status resolve_start_order(
        const std::vector<PluginDescriptor>&    descriptors,
        const std::vector<ServiceAvailability>& host_services,
        std::vector<std::size_t>&               order
    ) {
        order.clear();

        /// @note 每个服务只允许一个提供者。宿主服务也放在同一张表里，插件不能覆盖宿主，
        ///       缺少宿主服务时也走统一的缺失依赖报错。先插入宿主（宿主表内重复以先出现者
        ///       为准），再按选择顺序插入插件；插件重复提供立即失败并报出先占用者的 provider。
        std::unordered_map<std::string, Provider> providers;
        for (const auto& service : host_services) {
            providers.emplace(
                service.service,
                Provider{service.name, service.provider, service.version, -1}
            );
        }
        /// @note index 是调用方的选择顺序，后面在多个插件同时就绪时用作平局判据。
        for (std::size_t index = 0; index < descriptors.size(); ++index) {
            const auto& descriptor = descriptors[index];
            for (const auto& provision : descriptor.provides) {
                const auto inserted = providers.emplace(
                    provision.service,
                    Provider{
                        provision.name,
                        descriptor.id,
                        provision.version,
                        static_cast<int>(index)
                    }
                );
                if (!inserted.second) {
                    return error(
                        "duplicate provider for " + provision.name + ": " + descriptor.id +
                        " conflicts with " + inserted.first->second.provider
                    );
                }
            }
        }

        /// @note 建立依赖边。强制依赖缺失或版本不足在解析期就失败，早于任何插件代码；
        ///       可选依赖缺失或版本过旧时不加边，插件通过 find() 观察到该能力不可用。
        const auto                    count = descriptors.size();
        std::vector<std::vector<int>> dependents(count);
        std::vector<int>              indegree(count, 0);
        for (std::size_t index = 0; index < count; ++index) {
            const auto& descriptor = descriptors[index];
            for (const auto& requirement : descriptor.requires) {
                const auto provider = providers.find(requirement.service);
                if (provider == providers.end()) {
                    if (requirement.optional) {
                        continue;
                    }
                    return error(
                        "plugin " + descriptor.id + " missing dependency: " + requirement.name
                    );
                }
                if (provider->second.version < requirement.min_version) {
                    if (requirement.optional) {
                        continue;
                    }
                    return error(
                        "service version mismatch: " + requirement.name +
                        " requires >= " + std::to_string(requirement.min_version) + " but " +
                        provider->second.provider + " provides " +
                        std::to_string(provider->second.version)
                    );
                }
                /// @note 只有插件提供者形成拓扑边；宿主服务在 start 前已就绪，不需要排序。
                ///       插件 require 自己 provides 的服务会形成自环，最终按依赖循环报错。
                if (provider->second.plugin_index >= 0) {
                    dependents[static_cast<std::size_t>(provider->second.plugin_index)].push_back(
                        static_cast<int>(index)
                    );
                    ++indegree[index];
                }
            }
        }

        /// @note 稳定的拓扑排序。多个插件同时就绪时选择下标最小的那个，因此调用方的选择
        ///       顺序是平局时的决定因素；结果与 providers 的 unordered_map 迭代顺序无关。
        std::vector<bool> done(count, false);
        order.reserve(count);
        for (std::size_t step = 0; step < count; ++step) {
            int pick = -1;
            for (std::size_t index = 0; index < count; ++index) {
                if (!done[index] && indegree[index] == 0) {
                    pick = static_cast<int>(index);
                    break;
                }
            }
            /// @note 没有入度为 0 的节点说明剩余子图含环。报告所有未处理的插件：其中可能
            ///       有只是被环阻塞的下游插件，所以列表是超集，但足以定位问题。
            if (pick < 0) {
                std::string cycle;
                for (std::size_t index = 0; index < count; ++index) {
                    if (!done[index]) {
                        if (!cycle.empty()) {
                            cycle += ", ";
                        }
                        cycle += descriptors[index].id;
                    }
                }
                return error("dependency cycle among plugins: " + cycle);
            }
            done[static_cast<std::size_t>(pick)] = true;
            order.push_back(static_cast<std::size_t>(pick));
            for (const int dependent : dependents[static_cast<std::size_t>(pick)]) {
                --indegree[static_cast<std::size_t>(dependent)];
            }
        }
        return {};
    }

}  // namespace robot_mcap::detail
