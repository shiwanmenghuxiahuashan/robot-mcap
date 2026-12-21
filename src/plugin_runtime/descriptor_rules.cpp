#include "plugin_runtime/descriptor_rules.hpp"

#include <set>
#include <string>
#include <utility>

/// @file
/// @brief 描述符规则的实现。
/// @details 函数是纯校验，不抛异常、不访问全局状态；runtime 用返回的 Status 直接形成启动
///          失败，operation 固定为 "plugin_descriptor"。

namespace robot_mcap::detail {
    namespace {

        /// @brief 构造错误 Status。
        /// @param operation 操作名。
        /// @param detail 错误说明。
        /// @return Status。
        Status error(const char* operation, std::string detail) {
            return {operation, {}, std::move(detail)};
        }

        /// @brief 校验一条服务依赖。
        /// @details service 是 typeid 派生的标识，name 只用于诊断，都不可为空。min_version
        ///          必须为正：0 会让任何提供者都满足最低版本，掩盖丢失的版本声明。
        /// @param requirement 待校验的依赖。
        /// @return 合法时为 true。
        bool valid_service_requirement(const ServiceRequirement& requirement) {
            return !requirement.service.empty() && !requirement.name.empty() &&
                   requirement.min_version > 0;
        }

        /// @brief 校验一条服务提供。
        /// @details 提供版本同样必须为正，对应 ServiceProvision 的默认值 1。
        /// @param provision 待校验的提供。
        /// @return 合法时为 true。
        bool valid_service_provision(const ServiceProvision& provision) {
            return !provision.service.empty() && !provision.name.empty() && provision.version > 0;
        }

    }  // namespace

    /// @brief 校验插件描述符。
    /// @details ID 非空，依赖和提供的字段合法且不重复。版本必须为正；去重按 service_id 而不是
    ///          显示名。返回第一个错误，不抛异常。
    /// @note 参数与返回值文档见头文件。
    Status validate_descriptor(const PluginDescriptor& descriptor) {
        /// @note id 是选择键、提供者身份和依赖诊断的标识，空值无法被 start() 选中。
        if (descriptor.id.empty()) {
            return error("plugin_descriptor", "plugin id is empty");
        }
        /// @note 重复声明同一 service 会让解析生成两条相同依赖边，提前拒绝；错误信息用人类
        ///       可读的 name，而不是 typeid 字符串。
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
        /// @note 同一插件重复提供同一 service 会让服务表与描述符不一致，提前拒绝。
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
