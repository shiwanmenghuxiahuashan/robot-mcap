#pragma once

#include "robot_mcap/plugin_runtime.hpp"

// 描述符规则：只校验单个描述符内部的一致性，不接触服务表或其他插件。
// runtime 在创建插件对象后、依赖解析前调用它，让结构错误在任何 apply 之前
// 以同一种形式报告。

namespace robot_mcap::detail {

    // 校验插件描述符：ID 非空，依赖和提供的字段合法且不重复。版本必须为正；
    // 去重按 service_id 而不是显示名。这是纯规则，不接触服务表或插件对象，
    // 因此可以独立于运行时检查。返回第一个错误，不抛异常。
    Status validate_descriptor(const PluginDescriptor& descriptor);

}  // namespace robot_mcap::detail
