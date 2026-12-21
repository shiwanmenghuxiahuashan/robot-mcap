#pragma once

/// @file
/// @brief UTF-8 校验，供 mcap 和 recorder 校验字符串字段使用。
/// @details 只做 RFC 3629 的格式合法性检查：不规范化、不改写、不检查业务语义。

#include <string_view>

namespace robot_mcap::detail {

    /// @brief 检查是否为合法 UTF-8。
    /// @details 合法时返回 true：拒绝截断序列、过长编码、代理区码点和 U+10FFFF 以上的值。
    ///          空串合法。纯函数，可在任意线程并发调用。
    /// @param value 待检查的字节序列。
    /// @return 合法时为 true。
    bool valid_utf8(std::string_view value);

}  // namespace robot_mcap::detail
