#pragma once

/// @file
/// @brief 配置快照记录的上游 MCAP 库版本查询接口。
/// @details 实现在 src/mcap/mcap_vendor.cpp，值来自上游头文件，session 模块不需要包含
///          MCAP 头文件。

#include <string_view>

namespace robot_mcap::detail {

    /// @brief 返回配置快照里记录的上游 MCAP 库版本。
    /// @details 值由 mcap 模块提供，session 模块只负责格式化，因此格式代码不需要包含 MCAP
    ///          头文件。版本值来自 mcap::LibraryVersion（MCAP_LIBRARY_VERSION 宏），不在
    ///          这里手写；它由 cmake/Dependencies.cmake 固定的上游 GIT_TAG 决定（当前
    ///          v2.2.0）。改动上游 pin 时无需改本文件，但配置快照的内容会随之变化，需要
    ///          同步评审兼容性。返回值指向静态存储，生命周期覆盖整个进程；调用方不应把它
    ///          当作所有权字符串保存。
    /// @return 上游版本串，指向静态存储。
    std::string_view mcap_writer_version();

}  // namespace robot_mcap::detail
