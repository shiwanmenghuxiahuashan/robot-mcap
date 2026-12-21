#pragma once

/// @file
/// @brief SHA-256 增量摘要，供 io 的文件摘要与清单中的 sha256 字段使用；只依赖标准库。
/// @details 契约：update() 可在 finalize() 前调用任意次，size > 0 时 data 必须指向至少
///          size 字节；finalize() 只能调用一次，返回 64 个小写十六进制字符，调用后对象
///          不可再用。非线程安全：每个调用方持有自己的实例。

#include <cstddef>
#include <cstdint>
#include <string>
#include <string_view>

namespace robot_mcap::detail {

    /// @brief SHA-256 增量摘要器。
    /// @details 非线程安全；每个调用方持有自己的实例。
    class Sha256 {
       public:
        /// @brief 构造摘要器，初始化 FIPS 180-4 初始哈希值。
        Sha256();

        /// @brief 追加一段数据。
        /// @param data 数据指针；size > 0 时不能为空。
        /// @param size 字节数。
        void update(const void* data, std::size_t size);
        /// @brief 完成摘要并返回 64 个小写十六进制字符。
        /// @pre 只能调用一次；调用后对象不可再用。
        /// @return 64 个小写十六进制字符。
        std::string finalize();

       private:
        /// @brief 处理一个 64 字节块，更新内部状态。
        /// @param block 64 字节输入块。
        void transform(const std::uint8_t* block);

        std::uint32_t state_[8];     ///< 8 个 32 位状态字。
        std::uint64_t bit_length_;   ///< 累计输入的比特数（含缓冲中待处理字节）。
        std::uint8_t  buffer_[64];   ///< 未满一个块的待处理字节。
        std::size_t   buffer_size_;  ///< buffer_ 中有效字节数。
    };

    /// @brief 一次性计算整段数据的 SHA-256。
    /// @param data 待摘要的数据。
    /// @return 64 个小写十六进制字符。
    std::string sha256_hex(std::string_view data);

}  // namespace robot_mcap::detail
