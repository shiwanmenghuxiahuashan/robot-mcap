/// @file
/// @brief 第 2 层：读回 01_core_record 写出的会话。
/// @details 读取端只使用上游 mcap::McapReader，不 include 本仓库的 src/ 或 tests/ 代码。
///          这样看到的是独立读取方眼中的文件，而不是写入端自己的假设。

#include <cstddef>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <mcap/reader.hpp>
#include <string>

namespace {

    /// @brief 只打印前 12 字节，足够看清 01 的文本载荷，又不会淹没后面的消息。
    /// @param data 数据指针。
    /// @param size 数据长度。
    /// @return 十六进制文本。
    std::string to_hex(const std::byte* data, std::size_t size) {
        static constexpr char digits[] = "0123456789abcdef";
        const std::size_t     shown    = size < 12 ? size : 12;
        std::string           text;
        for (std::size_t index = 0; index < shown; ++index) {
            const auto value = static_cast<unsigned>(data[index]);
            text.push_back(digits[value >> 4]);
            text.push_back(digits[value & 0x0FU]);
        }
        if (size > shown) {
            text += "...";
        }
        return text;
    }

    int fail(const std::string& detail) {
        std::cerr << detail << '\n';
        return 1;
    }

}  // namespace

/// @brief 程序入口。
/// @param argc 参数个数。
/// @param argv 参数数组。
/// @return 进程退出码。
int main(int argc, char** argv) {
    const std::filesystem::path root =
        argc > 1 ? std::filesystem::path(argv[1]) : std::filesystem::path(".");
    const std::filesystem::path session = root / "01-core" / "session";

    /// @note 清单是 JSON 文本。示例不引入 JSON 库，直接原样打印，让读者看到完整字段。
    ///       生产读取器应该解析 JSON，并按 docs/contracts/session-v1.md 校验必需字段。
    std::ifstream manifest(session / "manifest.json");
    if (!manifest) {
        return fail(
            "cannot open " + (session / "manifest.json").string() + ", run 01_core_record first"
        );
    }
    std::cout << "== manifest.json ==\n";
    std::cout << manifest.rdbuf() << '\n';

    mcap::McapReader   reader;
    const mcap::Status opened = reader.open((session / "data_0000.mcap").string());
    if (!opened.ok()) {
        return fail("reader open failed: " + opened.message);
    }

    /// @note readSummary 填充通道表。没有 Summary 的文件会回退到顺序扫描。
    const mcap::Status summary = reader.readSummary(mcap::ReadSummaryMethod::AllowFallbackScan);
    if (!summary.ok()) {
        return fail("reader summary failed: " + summary.message);
    }

    std::cout << "== channels ==\n";
    for (const auto& [id, channel] : reader.channels()) {
        std::cout << "channel " << id << ": topic=" << channel->topic
                  << " encoding=" << channel->messageEncoding;
        if (const mcap::SchemaPtr schema = reader.schema(channel->schemaId)) {
            std::cout << " schema=" << schema->name << " (" << schema->encoding << ")";
        } else {
            std::cout << " schema=<none>";
        }
        std::cout << '\n';
    }

    std::cout << "== messages ==\n";
    std::size_t count = 0;
    auto        view  = reader.readMessages();
    for (auto iterator = view.begin(); iterator != view.end(); ++iterator) {
        const mcap::Message& message = iterator->message;
        std::cout << "message " << count << ": channel=" << message.channelId
                  << " log_time=" << message.logTime << " publish_time=" << message.publishTime
                  << " sequence=" << message.sequence << " bytes=" << message.dataSize
                  << " data=" << to_hex(message.data, message.dataSize) << '\n';
        ++count;
    }
    /// @note 迭代可能在中途遇到损坏记录。只数已读条数会漏掉这种情况，必须检查视图状态。
    if (!view.status().ok()) {
        return fail("reader iteration failed: " + view.status().message);
    }
    reader.close();

    if (count != 5) {
        return fail("expected 5 messages from 01_core_record, read " + std::to_string(count));
    }
    std::cout << "read " << count << " messages from " << session.string() << '\n';
    return 0;
}
