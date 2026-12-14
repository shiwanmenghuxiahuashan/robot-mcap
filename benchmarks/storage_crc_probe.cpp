#include <chrono>
#include <cstddef>
#include <cstdint>
#include <iostream>
#include <mcap/crc32.hpp>
#include <mcap/internal.hpp>
#include <vector>
int main() {
    std::vector<std::byte> data(1024 * 1024);
    std::uint32_t          value = 42;
    for (auto& byte : data) {
        value ^= value << 13;
        value ^= value >> 17;
        value ^= value << 5;
        byte = static_cast<std::byte>(value & 255);
    }
    std::uint32_t crc   = mcap::internal::CRC32_INIT;
    const auto    start = std::chrono::steady_clock::now();
    for (int i = 0; i < 4096; ++i) {
        crc = mcap::internal::crc32Update(crc, data.data(), data.size());
    }
    const double seconds =
        std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count();
    std::cout << "seconds,mib_per_s,crc\n"
              << seconds << ',' << 4096 / seconds << ',' << mcap::internal::crc32Final(crc) << '\n';
}
