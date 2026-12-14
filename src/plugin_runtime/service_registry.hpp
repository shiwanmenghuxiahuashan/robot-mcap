#pragma once

#include <cstdint>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <unordered_map>
#include <vector>

#include "robot_mcap/types.hpp"

// 服务表在业务模块中的位置：PluginRuntime、Context 和 RegistrationHandle
// 共享同一个实例；表项持有 shared_ptr<void>，撤销只移除表项，已取出的
// shared_ptr 仍保活对象。所有方法线程安全，服务对象的使用不持有注册表锁。

namespace robot_mcap::detail {

    // 实例级服务表。注册表与存活的 RegistrationHandle 共享所有权，所以句柄比
    // 运行时活得更久时也不会访问已释放的内存。每个 service 键只允许一个提供者。
    class ServiceRegistry {
       public:
        // find() 返回的副本；object 是共享所有权，调用方可以在锁外安全使用。
        struct Lookup {
            std::shared_ptr<void> object;
            std::string           name;
            std::string           provider;
            int                   version = 1;
        };

        // 依赖排序用的元数据快照；不复制 object，避免解析阶段延长插件服务寿命。
        struct Snapshot {
            std::string service;
            std::string name;
            std::string provider;
            int         version = 1;
        };

        // 宿主绑定服务。service/name 非空、version 为正、object 非空；同一 service
        // 重复绑定时失败。token 可为空，插件提供时用它精确撤销。
        Status bind(
            const std::string&    service,
            std::string           name,
            int                   version,
            std::string           provider,
            std::shared_ptr<void> object,
            std::uint64_t*        token = nullptr
        );
        // 插件提供服务，强制返回 token；与 bind 分开是因为宿主不需要句柄。
        Status provide(
            const std::string&    service,
            const std::string&    name,
            int                   version,
            const std::string&    provider,
            std::shared_ptr<void> object,
            std::uint64_t&        token
        );
        // 未注册返回 nullopt。返回的对象副本在锁外安全，其他线程撤销不会销毁它。
        std::optional<Lookup> find(const std::string& service) const;
        // 仅当 token 仍匹配当前表项时删除，旧句柄不能误删同键的新注册。
        void revoke(const std::string& service, std::uint64_t token);
        // 按插件 id 批量撤销；shutdown 在销毁插件和卸载模块前调用。
        void revoke_provider(const std::string& provider);
        // 返回全部表项的元数据。顺序未定义（底层 unordered_map），调用方不能依赖。
        std::vector<Snapshot> snapshot() const;
        // 清空整表。运行时在模块卸载之后调用，此时应只剩宿主服务。
        void clear();

       private:
        struct Entry {
            std::string           name;
            std::string           provider;
            int                   version = 0;
            std::shared_ptr<void> object;
            std::uint64_t         token = 0;
        };

        mutable std::mutex                     mutex_;  // 保护 entries_ 和 next_token_。
        std::unordered_map<std::string, Entry> entries_;
        std::uint64_t                          next_token_ = 1;  // 递增注册令牌，0 从不分配。
    };

}  // namespace robot_mcap::detail
