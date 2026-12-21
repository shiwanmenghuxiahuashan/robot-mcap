#include "common/sha256.hpp"

/// @file
/// @brief SHA-256 实现（FIPS 180-4）。
/// @details io 的文件摘要和清单的 schema 摘要都走这里，清单里的 sha256 字段因此和实际
///          文件内容或原始字节使用同一套实现。实例只持有自己的状态，不共享任何可变全局状态。

#include <algorithm>
#include <cstring>

namespace robot_mcap::detail {
    namespace {

        /// @brief FIPS 180-4 的 64 个轮常量：前 64 个素数立方根小数部分的前 32 位。
        constexpr std::uint32_t kRoundConstants[64] = {
            0x428a2f98U, 0x71374491U, 0xb5c0fbcfU, 0xe9b5dba5U, 0x3956c25bU, 0x59f111f1U,
            0x923f82a4U, 0xab1c5ed5U, 0xd807aa98U, 0x12835b01U, 0x243185beU, 0x550c7dc3U,
            0x72be5d74U, 0x80deb1feU, 0x9bdc06a7U, 0xc19bf174U, 0xe49b69c1U, 0xefbe4786U,
            0x0fc19dc6U, 0x240ca1ccU, 0x2de92c6fU, 0x4a7484aaU, 0x5cb0a9dcU, 0x76f988daU,
            0x983e5152U, 0xa831c66dU, 0xb00327c8U, 0xbf597fc7U, 0xc6e00bf3U, 0xd5a79147U,
            0x06ca6351U, 0x14292967U, 0x27b70a85U, 0x2e1b2138U, 0x4d2c6dfcU, 0x53380d13U,
            0x650a7354U, 0x766a0abbU, 0x81c2c92eU, 0x92722c85U, 0xa2bfe8a1U, 0xa81a664bU,
            0xc24b8b70U, 0xc76c51a3U, 0xd192e819U, 0xd6990624U, 0xf40e3585U, 0x106aa070U,
            0x19a4c116U, 0x1e376c08U, 0x2748774cU, 0x34b0bcb5U, 0x391c0cb3U, 0x4ed8aa4aU,
            0x5b9cca4fU, 0x682e6ff3U, 0x748f82eeU, 0x78a5636fU, 0x84c87814U, 0x8cc70208U,
            0x90befffaU, 0xa4506cebU, 0xbef9a3f7U, 0xc67178f2U,
        };

        /// @brief FIPS 180-4 初始哈希值：前 8 个素数平方根小数部分的前 32 位。
        constexpr std::uint32_t kInitialState[8] = {
            0x6a09e667U,
            0xbb67ae85U,
            0x3c6ef372U,
            0xa54ff53aU,
            0x510e527fU,
            0x9b05688cU,
            0x1f83d9abU,
            0x5be0cd19U,
        };

        /// @brief 32 位循环右移。
        /// @pre 1 <= shift <= 31。
        /// @param value 待移位值。
        /// @param shift 移位位数。
        /// @return 循环右移后的值。
        constexpr std::uint32_t rotate_right(std::uint32_t value, unsigned shift) {
            return (value >> shift) | (value << (32U - shift));
        }

    }  // namespace

    /// @brief 构造摘要器，初始化 FIPS 180-4 初始哈希值。
    Sha256::Sha256() : state_{}, bit_length_(0), buffer_{}, buffer_size_(0) {
        std::memcpy(state_, kInitialState, sizeof(state_));
    }

    /// @brief 追加一段数据；参数文档见头文件。
    /// @details 先累计总位数（finalize 的填充尾部要用），再按 64 字节块消费；不足一块的余量
    ///          留在 buffer_ 里等下一次 update。
    void Sha256::update(const void* data, std::size_t size) {
        if (size == 0) {
            return;
        }
        const auto* bytes = static_cast<const std::uint8_t*>(data);
        bit_length_ += static_cast<std::uint64_t>(size) * 8U;
        while (size > 0) {
            const auto take = std::min<std::size_t>(size, sizeof(buffer_) - buffer_size_);
            std::memcpy(buffer_ + buffer_size_, bytes, take);
            buffer_size_ += take;
            bytes += take;
            size -= take;
            if (buffer_size_ == sizeof(buffer_)) {
                transform(buffer_);
                buffer_size_ = 0;
            }
        }
    }

    /// @brief 完成摘要并返回 64 个小写十六进制字符；前置条件见头文件。
    /// @details 按 FIPS 180-4 填充：先补 0x80，再补 0 直到长度模 64 余 56，最后 8 字节以
    ///          大端写入填充前的总位数。
    std::string Sha256::finalize() {
        const std::uint64_t bit_length = bit_length_;
        buffer_[buffer_size_++]        = 0x80U;
        if (buffer_size_ > 56) {
            while (buffer_size_ < sizeof(buffer_)) {
                buffer_[buffer_size_++] = 0;
            }
            transform(buffer_);
            buffer_size_ = 0;
        }
        while (buffer_size_ < 56) {
            buffer_[buffer_size_++] = 0;
        }
        for (int index = 7; index >= 0; --index) {
            buffer_[buffer_size_++] = static_cast<std::uint8_t>(bit_length >> (index * 8));
        }
        transform(buffer_);

        static constexpr char kHex[] = "0123456789abcdef";
        /// @note state_ 的每个 32 位字按高位到低位展开成小写十六进制。
        std::string result;
        result.reserve(64);
        for (const auto word : state_) {
            for (int shift = 28; shift >= 0; shift -= 4) {
                result.push_back(kHex[(word >> shift) & 0x0fU]);
            }
        }
        return result;
    }

    /// @brief 处理一个 64 字节块，更新内部状态；参数文档见头文件。
    void Sha256::transform(const std::uint8_t* block) {
        std::uint32_t words[64];
        /// @note 前 16 个字按大端从 64 字节块解出，其余 48 个字由消息扩展递推。
        for (std::size_t index = 0; index < 16; ++index) {
            words[index] = (static_cast<std::uint32_t>(block[index * 4]) << 24U) |
                           (static_cast<std::uint32_t>(block[index * 4 + 1]) << 16U) |
                           (static_cast<std::uint32_t>(block[index * 4 + 2]) << 8U) |
                           static_cast<std::uint32_t>(block[index * 4 + 3]);
        }
        for (std::size_t index = 16; index < 64; ++index) {
            const auto s0 = rotate_right(words[index - 15], 7) ^
                            rotate_right(words[index - 15], 18) ^ (words[index - 15] >> 3U);
            const auto s1 = rotate_right(words[index - 2], 17) ^
                            rotate_right(words[index - 2], 19) ^ (words[index - 2] >> 10U);
            words[index]  = words[index - 16] + s0 + words[index - 7] + s1;
        }

        auto a = state_[0];
        auto b = state_[1];
        auto c = state_[2];
        auto d = state_[3];
        auto e = state_[4];
        auto f = state_[5];
        auto g = state_[6];
        auto h = state_[7];

        /// @note FIPS 180-4 的 64 轮压缩函数；工作变量滚动更新，循环结束后加回 state_。
        for (std::size_t index = 0; index < 64; ++index) {
            const auto s1       = rotate_right(e, 6) ^ rotate_right(e, 11) ^ rotate_right(e, 25);
            const auto choose   = (e & f) ^ (~e & g);
            const auto temp1    = h + s1 + choose + kRoundConstants[index] + words[index];
            const auto s0       = rotate_right(a, 2) ^ rotate_right(a, 13) ^ rotate_right(a, 22);
            const auto majority = (a & b) ^ (a & c) ^ (b & c);
            const auto temp2    = s0 + majority;
            h                   = g;
            g                   = f;
            f                   = e;
            e                   = d + temp1;
            d                   = c;
            c                   = b;
            b                   = a;
            a                   = temp1 + temp2;
        }

        state_[0] += a;
        state_[1] += b;
        state_[2] += c;
        state_[3] += d;
        state_[4] += e;
        state_[5] += f;
        state_[6] += g;
        state_[7] += h;
    }

    /// @brief 一次性计算整段数据的 SHA-256；参数与返回值文档见头文件。
    std::string sha256_hex(std::string_view data) {
        Sha256 digest;
        digest.update(data.data(), data.size());
        return digest.finalize();
    }

}  // namespace robot_mcap::detail
