#pragma once

#include <string_view>

namespace robot_mcap::detail {

// 配置快照里记录的上游 MCAP 库版本。值由存储层提供，session 模块只负责格式化，
// 因此格式代码不需要包含 MCAP 头文件。
std::string_view mcap_writer_version();

}  // namespace robot_mcap::detail
