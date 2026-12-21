#include "plugin_runtime/service_registry.hpp"

#include <utility>

/// @file
/// @brief 服务表的增删查实现。
/// @details 所有操作在 mutex_ 下修改或复制表项，返回值尽量是元数据快照而不是内部引用，避免
///          调用方在锁外访问注册表结构。调用方是 PluginRuntime、Context 和
///          RegistrationHandle。

namespace robot_mcap::detail {

    /// @brief 宿主绑定的入口。
    /// @details service/name 为空、版本非正或对象为空都拒绝：这些字段用于依赖解析和诊断，
    ///          缺失后无法定位是哪一个提供者出了问题。
    Status ServiceRegistry::bind(
        const std::string&    service,
        std::string           name,
        int                   version,
        std::string           provider,
        std::shared_ptr<void> object,
        std::uint64_t*        token
    ) {
        if (service.empty() || name.empty() || version <= 0 || !object) {
            return {"service_bind", {}, "service id, name and version are required"};
        }
        /// @note 每个 service 键只允许一个提供者。必须在覆盖前失败：已在使用的依赖不能指向
        ///       被替换掉的对象。
        std::lock_guard lock(mutex_);
        if (entries_.find(service) != entries_.end()) {
            return {"service_bind", {}, "duplicate provider for " + name};
        }
        Entry entry;
        entry.name     = std::move(name);
        entry.provider = std::move(provider);
        entry.version  = version;
        entry.object   = std::move(object);
        /// @note token 单调递增并随表项保存，撤销时比对；0 从不分配，可作无效值。
        entry.token = next_token_++;
        if (token != nullptr) {
            *token = entry.token;
        }
        /// @note 调用方只拿 token，不持有迭代器或引用，因此 rehash 不影响它。
        entries_.emplace(service, std::move(entry));
        return {};
    }

    /// @brief 插件提供服务的入口：复用 bind，但强制要求 token，句柄靠它撤销。
    Status ServiceRegistry::provide(
        const std::string&    service,
        const std::string&    name,
        int                   version,
        const std::string&    provider,
        std::shared_ptr<void> object,
        std::uint64_t&        token
    ) {
        return bind(service, name, version, provider, std::move(object), &token);
    }

    /// @brief 查找服务。
    /// @details 在锁内复制 shared_ptr。解锁后撤销只会删除表项，不会销毁仍被调用方持有的对象。
    std::optional<ServiceRegistry::Lookup> ServiceRegistry::find(const std::string& service) const {
        std::lock_guard lock(mutex_);
        const auto      entry = entries_.find(service);
        if (entry == entries_.end()) {
            return std::nullopt;
        }
        return Lookup{
            entry->second.object,
            entry->second.name,
            entry->second.provider,
            entry->second.version
        };
    }

    /// @brief 仅当 token 仍匹配当前表项时删除。
    /// @details token 不匹配说明该键已被新注册占用；旧句柄必须放弃撤销，否则会误删新提供者。
    void ServiceRegistry::revoke(const std::string& service, std::uint64_t token) {
        std::lock_guard lock(mutex_);
        const auto      entry = entries_.find(service);
        if (entry != entries_.end() && entry->second.token == token) {
            entries_.erase(entry);
        }
    }

    /// @brief 删除该插件提供的全部服务。
    /// @details shutdown 在销毁插件对象和卸载模块之前调用，保证服务对象在模块仍加载时销毁。
    void ServiceRegistry::revoke_provider(const std::string& provider) {
        std::lock_guard lock(mutex_);
        for (auto entry = entries_.begin(); entry != entries_.end();) {
            if (entry->second.provider == provider) {
                entry = entries_.erase(entry);
            } else {
                ++entry;
            }
        }
    }

    /// @brief 返回全部表项的元数据。
    /// @details 只复制元数据，不复制 object；顺序来自 unordered_map，调用方不能依赖。
    std::vector<ServiceRegistry::Snapshot> ServiceRegistry::snapshot() const {
        std::lock_guard       lock(mutex_);
        std::vector<Snapshot> result;
        result.reserve(entries_.size());
        for (const auto& entry : entries_) {
            result.push_back(
                {entry.first, entry.second.name, entry.second.provider, entry.second.version}
            );
        }
        return result;
    }

    /// @brief 清空整表。
    /// @details 运行时在模块卸载后调用，此时应只剩宿主服务。
    void ServiceRegistry::clear() {
        std::lock_guard lock(mutex_);
        entries_.clear();
    }

}  // namespace robot_mcap::detail
