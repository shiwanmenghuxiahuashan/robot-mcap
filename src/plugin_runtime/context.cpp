#include <stdexcept>
#include <string>
#include <utility>

#include "plugin_runtime/service_registry.hpp"
#include "robot_mcap/plugin_runtime.hpp"

/// @file
/// @brief Context 的实现：按描述符约束访问实例服务表。
/// @details require/find 只能取 requires 中声明过的服务，provide 只能注册 provides 中
///          声明过的服务；越界访问抛异常，防止插件绕过装配期检查。

namespace robot_mcap {

    /// @brief 按服务标识取得必需服务。
    std::shared_ptr<void> Context::require_erased(const std::string& service) {
        /// @note 只允许使用描述符中声明的依赖，防止插件绕过装配检查。未声明就查询是编程
        ///       错误，直接抛异常。
        const ServiceRequirement* requirement = nullptr;
        for (const auto& candidate : descriptor_->requires) {
            if (candidate.service == service) {
                requirement = &candidate;
                break;
            }
        }
        if (requirement == nullptr) {
            throw std::runtime_error("service is not declared as a requirement: " + service);
        }
        /// @note require() 是强制访问：即使描述符把依赖标为 optional，缺失或版本不足也抛
        ///       异常。可选能力应当用 find() 探测。
        const auto lookup = registry_->find(service);
        if (!lookup) {
            throw std::runtime_error("missing dependency: " + requirement->name);
        }
        if (lookup->version < requirement->min_version) {
            throw std::runtime_error(
                "service version mismatch: " + requirement->name +
                " requires >= " + std::to_string(requirement->min_version) +
                " but provider offers " + std::to_string(lookup->version)
            );
        }
        return lookup->object;
    }

    /// @brief 按服务标识查找可选服务。
    /// @details find() 只要求依赖在描述符中声明过；服务不存在时返回 null，由调用方判断这是
    ///          否是可接受的能力缺失。
    std::shared_ptr<void> Context::find_erased(const std::string& service) {
        const ServiceRequirement* requirement = nullptr;
        for (const auto& candidate : descriptor_->requires) {
            if (candidate.service == service) {
                requirement = &candidate;
                break;
            }
        }
        if (requirement == nullptr) {
            throw std::runtime_error("service is not declared as a requirement: " + service);
        }
        const auto lookup = registry_->find(service);
        if (!lookup) {
            return nullptr;
        }
        if (lookup->version < requirement->min_version) {
            /// @note 可选依赖版本不满足时视为不可用；强制依赖仍然报错。
            if (requirement->optional) {
                return nullptr;
            }
            throw std::runtime_error(
                "service version mismatch: " + requirement->name +
                " requires >= " + std::to_string(requirement->min_version) +
                " but provider offers " + std::to_string(lookup->version)
            );
        }
        return lookup->object;
    }

    /// @brief 按服务标识注册提供的服务。
    /// @details 只允许提供描述符中声明的服务，未声明即抛异常；对象为空说明装配代码有缺陷，
    ///          同样在注册前拒绝。返回的句柄必须交给插件 Scope 持有。
    RegistrationHandle
    Context::provide_erased(const std::string& service, std::shared_ptr<void> object) {
        const ServiceProvision* provision = nullptr;
        for (const auto& candidate : descriptor_->provides) {
            if (candidate.service == service) {
                provision = &candidate;
                break;
            }
        }
        if (provision == nullptr) {
            throw std::runtime_error("service is not declared as a provision: " + service);
        }
        if (!object) {
            throw std::runtime_error("service object is null: " + provision->name);
        }
        std::uint64_t token  = 0;
        const Status  status = registry_->provide(
            service,
            provision->name,
            provision->version,
            descriptor_->id,
            std::move(object),
            token
        );
        if (!status.ok()) {
            throw std::runtime_error(status.detail);
        }
        /// @note 句柄与注册表共享所有权，撤销时按 token 精确删除本次注册。token 由注册表
        ///       递增分配，旧句柄不会误删之后注册到同一 service 键上的新对象。句柄一旦丢弃
        ///       注册立即撤销，apply() 返回后的提供校验会失败，所以必须交给 scope.own()。
        auto registry = registry_;
        return RegistrationHandle([registry, service, token] { registry->revoke(service, token); });
    }

}  // namespace robot_mcap
