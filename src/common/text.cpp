#include "common/text.hpp"

/// @file
/// @brief valid_utf8 的实现：单遍前向扫描，不分配内存、不抛异常。
/// @details 任何非法字节序列立即返回 false，因此调用方不能从返回值定位错误位置。

#include <cstddef>

namespace robot_mcap::detail {

    /// @brief 检查是否为合法 UTF-8；参数与返回值文档见头文件。
    bool valid_utf8(std::string_view value) {
        for (std::size_t position = 0; position < value.size();) {
            const auto lead = static_cast<unsigned char>(value[position++]);
            if (lead < 0x80) {
                continue;
            }
            /// @note 0x80–0xBF 是孤立的后续字节；0xC0、0xC1 只能编码过长序列；
            ///       0xF5 起超出 U+10FFFF，全部非法。
            if (lead < 0xc2 || lead > 0xf4) {
                return false;
            }
            std::size_t continuation = 1;
            /// @note 引导字节决定后续字节数：0xF0 起三个，0xE0 起两个，其余一个。
            if (lead >= 0xf0) {
                continuation = 3;
            } else if (lead >= 0xe0) {
                continuation = 2;
            }
            /// @note 先确认剩余长度，避免读越界；position 至少为 1，减法不会回绕。
            if (continuation > value.size() - position) {
                return false;
            }
            /// @note 排除过长编码、代理区码点和 U+10FFFF 以上的值：
            ///       E0 后必须 >= A0，ED 后必须 < A0，F0 后必须 >= 90，F4 后必须 < 90。
            const auto second = static_cast<unsigned char>(value[position]);
            if ((lead == 0xe0 && second < 0xa0) || (lead == 0xed && second >= 0xa0) ||
                (lead == 0xf0 && second < 0x90) || (lead == 0xf4 && second >= 0x90)) {
                return false;
            }
            for (std::size_t index = 0; index < continuation; ++index) {
                /// @note 其余字节必须落在 10xxxxxx。
                const auto byte = static_cast<unsigned char>(value[position++]);
                if (byte < 0x80 || byte > 0xbf) {
                    return false;
                }
            }
        }
        return true;
    }

}  // namespace robot_mcap::detail
