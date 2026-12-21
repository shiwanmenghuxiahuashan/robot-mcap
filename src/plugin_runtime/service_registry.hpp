#pragma once

/// @file
/// @brief 实例级服务表。
/// @details 服务表在业务模块中的位置：PluginRuntime、Context 和 RegistrationHandle 共享同一个
///          实例；表项持有 shared_ptr<void>，撤销只移除表项，已取出的 shared_ptr 仍保活对象。
///          所有方法线程安全，服务对象的使用不持有注册表锁。

#include <cstdint>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <unordered_map>
#include <vector>

#include "robot_mcap/types.hpp"

namespace robot_mcap::detail {

    /// @brief 实例级服务表。
    /// @details 注册表与存活的 RegistrationHandle 共享所有权，所以句柄比运行时活得更久时也
    ///          不会访问已释放的内存。每个 service 键只允许一个提供者。
    class ServiceRegistry {
       public:
        /// @brief find() 返回的副本。
        /// @details object 是共享所有权，调用方可以在锁外安全使用。
        struct Lookup {
            std::shared_ptr<void> object;       ///< 服务对象。
            std::string           name;         ///< 诊断用名称。
            std::string           provider;     ///< 提供者 id。
            int                   version = 1;  ///< 服务版本。
        };

        /// @brief 依赖排序用的元数据快照。
        /// @details 不复制 object，避免解析阶段延长插件服务寿命。
        struct Snapshot {
            std::string service;      ///< 服务标识。
            std::string name;         ///< 诊断用名称。
            std::string provider;     ///< 提供者 id。
            int         version = 1;  ///< 服务版本。
        };

        /// @brief 宿主绑定服务。
        /// @details service/name 非空、version 为正、object 非空；同一 service 重复绑定时失败。
        ///          token 可为空，插件提供时用它精确撤销。
        /// @param service 服务标识。
        /// @param name 诊断用名称。
        /// @param version 服务版本。
        /// @param provider 提供者 id。
        /// @param object 服务对象。
        /// @param token 可选输出：注册令牌。
        /// @return 成功时为空 Status。
        Status bind(
            const std::string&    service,
            std::string           name,
            int                   version,
            std::string           provider,
            std::shared_ptr<void> object,
            std::uint64_t*        token = nullptr
        );
        /// @brief 插件提供服务，强制返回 token。
        /// @details 与 bind 分开是因为宿主不需要句柄。
        /// @param service 服务标识。
        /// @param name 诊断用名称。
        /// @param version 服务版本。
        /// @param provider 提供者 id。
        /// @param object 服务对象。
        /// @param token 输出：注册令牌。
        /// @return 成功时为空 Status。
        Status provide(
            const std::string&    service,
            const std::string&    name,
            int                   version,
            const std::string&    provider,
            std::shared_ptr<void> object,
            std::uint64_t&        token
        );
        /// @brief 查找服务。
        /// @details 未注册返回 nullopt。返回的对象副本在锁外安全，其他线程撤销不会销毁它。
        /// @param service 服务标识。
        /// @return 服务副本或 nullopt。
        std::optional<Lookup> find(const std::string& service) const;
        /// @brief 仅当 token 仍匹配当前表项时删除。
        /// @details 旧句柄不能误删同键的新注册。
        /// @param service 服务标识。
        /// @param token 注册令牌。
        void revoke(const std::string& service, std::uint64_t token);
        /// @brief 按插件 id 批量撤销。
        /// @details shutdown 在销毁插件和卸载模块前调用。
        /// @param provider 提供者 id。
        void revoke_provider(const std::string& provider);
        /// @brief 返回全部表项的元数据。
        /// @details 顺序未定义（底层 unordered_map），调用方不能依赖。
        /// @return 表项快照列表。
        std::vector<Snapshot> snapshot() const;
        /// @brief 清空整表。
        /// @details 运行时在模块卸载之后调用，此时应只剩宿主服务。
        void clear();

       private:
        /// @brief 表项。
        struct Entry {
            std::string           name;         ///< 诊断用名称。
            std::string           provider;     ///< 提供者 id。
            int                   version = 0;  ///< 服务版本。
            std::shared_ptr<void> object;       ///< 服务对象。
            std::uint64_t         token = 0;    ///< 注册令牌。
        };

        mutable std::mutex                     mutex_;           ///< 保护 entries_ 和 next_token_。
        std::unordered_map<std::string, Entry> entries_;         ///< 服务标识到表项。
        std::uint64_t                          next_token_ = 1;  ///< 递增注册令牌，0 从不分配。
    };

}  // namespace robot_mcap::detail
