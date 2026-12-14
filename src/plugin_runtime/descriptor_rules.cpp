#include "plugin_runtime/descriptor_rules.hpp"

#include <set>
#include <string>
#include <utility>

// 描述符规则的实现。函数是纯校验，不抛异常、不访问全局状态；runtime 用返回
// 的 Status 直接形成启动失败，operation 固定为 "plugin_descriptor"。

namespace robot_mcap::detail {
    namespace {

        Status error(const char* operation, std::string detail) {
            return {operation, {}, std::move(detail)};
        }

        // service 是 typeid 派生的标识，name 只用于诊断，都不可为空。min_version 必须
        // 为正：0 会让任何提供者都满足最低版本，掩盖丢失的版本声明。
        bool valid_service_requirement(const ServiceRequirement& requirement) {
            return !requirement.service.empty() && !requirement.name.empty() &&
                   requirement.min_version > 0;
        }

        // 提供版本同样必须为正，对应 ServiceProvision 的默认值 1。
        bool valid_service_provision(const ServiceProvision& provision) {
            return !provision.service.empty() && !provision.name.empty() && provision.version > 0;
        }

    }  // namespace

    Status validate_descriptor(const PluginDescriptor& descriptor) {
        // id 是选择键、提供者身份和依赖诊断的标识，空值无法被 start() 选中。
        if (descriptor.id.empty()) {
            return error("plugin_descriptor", "plugin id is empty");
        }
        // 重复声明同一 service 会让解析生成两条相同依赖边，提前拒绝；错误信息用
        // 人类可读的 name，而不是 typeid 字符串。
        std::set<std::string> required;
        for (const auto& requirement : descriptor.requires) {
            if (!valid_service_requirement(requirement)) {
                return error(
                    "plugin_descriptor",
                    "plugin " + descriptor.id + " has an invalid service requirement"
                );
            }
            if (!required.insert(requirement.service).second) {
                return error(
                    "plugin_descriptor",
                    "plugin " + descriptor.id + " declares a duplicate requirement " +
                        requirement.name
                );
            }
        }
        // 同一插件重复提供同一 service 会让服务表与描述符不一致，提前拒绝。
        std::set<std::string> provided;
        for (const auto& provision : descriptor.provides) {
            if (!valid_service_provision(provision)) {
                return error(
                    "plugin_descriptor",
                    "plugin " + descriptor.id + " has an invalid service provision"
                );
            }
            if (!provided.insert(provision.service).second) {
                return error(
                    "plugin_descriptor",
                    "plugin " + descriptor.id + " declares a duplicate provision " + provision.name
                );
            }
        }
        return {};
    }

}  // namespace robot_mcap::detail
