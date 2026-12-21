/// @file
/// @brief 上游 MCAP 在核心库中的唯一实现单元（unity TU）。
/// @details 核心库内 MCAP_IMPLEMENTATION 只能在这里展开一次，否则头文件里的函数和全局
///          对象会在多个 TU 中重复定义；benchmark 的同版对照插件在独立库中另有展开。
///          上游版本由 cmake/Dependencies.cmake 的 GIT_TAG 固定（当前 v2.2.0），版本字符串
///          从上游头文件读取，不在这里手写。
#define MCAP_IMPLEMENTATION
#include <mcap/reader.hpp>
#include <mcap/writer.hpp>

#include "mcap/writer_version.hpp"

namespace robot_mcap::detail {

    /// @brief 返回上游编译期版本（MCAP_LIBRARY_VERSION 宏，当前 "2.2.0"）。
    /// @details 上游也会把同一版本号写进每个 MCAP Header 的 library 字段（带 mcap-cpp/
    ///          前缀），因此配置快照和文件自身 Header 不会不一致。返回值指向静态存储，
    ///          生命周期覆盖整个进程。
    /// @return 上游版本串。
    std::string_view mcap_writer_version() {
        return mcap::LibraryVersion;
    }

}  // namespace robot_mcap::detail
