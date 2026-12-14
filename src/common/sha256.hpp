#pragma once

// SHA-256 增量摘要，供 io 的文件摘要与清单校验使用；只依赖标准库。
// 契约：update() 可在 finalize() 前调用任意次，size > 0 时 data 必须指向至少
// size 字节；finalize() 只能调用一次，返回 64 个小写十六进制字符，调用后对象不可再用。
// 非线程安全：每个调用方持有自己的实例。

#include <cstddef>
#include <cstdint>
#include <string>
#include <string_view>

namespace robot_mcap::detail {

    class Sha256 {
       public:
        Sha256();

        void        update(const void* data, std::size_t size);
        std::string finalize();

       private:
        void transform(const std::uint8_t* block);

        std::uint32_t state_[8];
        std::uint64_t bit_length_;
        std::uint8_t  buffer_[64];
        std::size_t   buffer_size_;
    };

    // 一次性计算整段数据的 SHA-256，返回 64 个小写十六进制字符。
    std::string sha256_hex(std::string_view data);

}  // namespace robot_mcap::detail
