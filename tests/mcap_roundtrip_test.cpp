/// @file
/// @brief 单文件 MCAP 往返测试：用 McapFile 写入，再用上游 mcap::McapReader 读回，验证
///        schema、原始载荷、纳秒时间戳、sequence 和通道复用规则在字节层面不变。
/// @details 不经过 Recorder、会话目录或清单，只锁定 mcap 模块对上游写入器的适配。由 CTest
///          目标 mcap_roundtrip 调用，唯一参数是测试输出目录；用例通常先删除自己的旧文件，
///          test_existing_file 例外，它复用前一步的输出。失败通常意味着适配层丢了字段，或上游
///          写入器的索引、压缩选项被改动。

#include <array>
#include <filesystem>
#include <iostream>
#include <mcap/reader.hpp>
#include <stdexcept>
#include <string_view>

#include "robot_mcap/mcap_file.hpp"

namespace {

    /// @brief 测试侧断言辅助。
    /// @details 没有引入测试框架：断言失败即抛异常，main 捕获后返回 1。Status 重载把
    ///          operation 和 detail 拼进错误信息，失败时能定位到具体调用。
    void require(bool condition, const char* detail) {
        if (!condition) {
            throw std::runtime_error(detail);
        }
    }

    void require(const robot_mcap::Status& status) {
        if (!status.ok()) {
            throw std::runtime_error(status.operation + ": " + status.detail);
        }
    }

    /// @brief 锁定写入适配的对外承诺。
    /// @details 相同通道描述复用 ID，编码变化拒绝；SourceRequired 通道缺 publish time 必须
    ///          失败，默认 LogTimeOnly 通道多给 publish time 也必须失败；schema、原始字节、
    ///          纳秒时间和源 sequence 原样进入 MCAP；默认不压缩，带 Chunk 索引和逐通道消息索引。
    ///          时间取固定非零纳秒值，publish_time 比 log_time 少 1 ns，字段互换或回填都会被断言
    ///          发现；原始载荷含 0x00/0xff，能发现按文本处理载荷的实现。
    void test_roundtrip(const std::filesystem::path& directory) {
        using namespace robot_mcap;
        const auto path = directory / "roundtrip.mcap";
        std::filesystem::remove(path);
        McapFile writer;
        require(writer.open(path));
        constexpr std::string_view schema_data = R"({"type":"object"})";
        constexpr std::string_view payload     = R"({"celsius":23.5})";
        const ChannelSpec          temperature{
            "/sensor/temperature",
            "json",
            SchemaSpec{"Temperature", "jsonschema", std::string(schema_data)},
            PublishTimePolicy::SourceRequired,
            {{"offered_qos_profiles", "- reliability: 1"}},
        };
        ChannelId temperature_id = 0;
        require(writer.register_channel(temperature, temperature_id));
        ChannelId duplicate_id = 0;
        require(writer.register_channel(temperature, duplicate_id));
        require(duplicate_id == temperature_id, "identical channel must reuse its ID");
        auto changed             = temperature;
        changed.message_encoding = "raw";
        require(
            !writer.register_channel(changed, duplicate_id).ok(),
            "changed encoding must not reuse the topic"
        );
        auto changed_metadata                             = temperature;
        changed_metadata.metadata["offered_qos_profiles"] = "- reliability: 2";
        require(
            !writer.register_channel(changed_metadata, duplicate_id).ok(),
            "changed metadata must not reuse the topic"
        );

        ChannelId raw_id = 0;
        require(writer.register_channel({"/sensor/raw", "raw", std::nullopt}, raw_id));
        constexpr std::uint64_t log_time     = 1794326400000000000ULL;
        constexpr std::uint64_t publish_time = 1794326399999999999ULL;
        const auto*             data         = reinterpret_cast<const std::byte*>(payload.data());
        require(
            !writer
                 .write(
                     temperature_id,
                     {log_time, std::nullopt, data, payload.size(), 0, std::nullopt}
                 )
                 .ok(),
            "source-required channel accepted missing publish time"
        );
        require(writer.write(
            temperature_id,
            {log_time, publish_time, data, payload.size(), 42, std::nullopt}
        ));
        const std::array raw{std::byte{0x00}, std::byte{0xff}};
        require(
            !writer
                 .write(
                     raw_id,
                     {log_time + 1, publish_time, raw.data(), raw.size(), 0, std::nullopt}
                 )
                 .ok(),
            "log-only channel accepted source publish time"
        );
        require(writer.write(
            raw_id,
            {log_time + 1, std::nullopt, raw.data(), raw.size(), 0, std::nullopt}
        ));
        require(writer.finish());

        mcap::McapReader reader;
        require(reader.open(path.string()).ok(), "upstream Reader could not open the MCAP");
        require(
            reader.readSummary(mcap::ReadSummaryMethod::NoFallbackScan).ok(),
            "summary missing"
        );
        require(reader.chunkIndexes().size() == 1, "indexed chunk missing");
        require(
            reader.chunkIndexes().front().messageIndexOffsets.size() == 2,
            "per-channel message index missing"
        );
        require(reader.chunkIndexes().front().compression.empty(), "default chunk was compressed");

        auto messages = reader.readMessages();
        auto it       = messages.begin();
        require(it != messages.end(), "temperature message missing");
        require(
            it->channel->topic == "/sensor/temperature" && it->channel->messageEncoding == "json",
            "temperature channel changed"
        );
        require(
            it->channel->metadata ==
                mcap::KeyValueMap{{"offered_qos_profiles", "- reliability: 1"}},
            "channel metadata changed"
        );
        require(
            it->schema && it->schema->name == "Temperature" && it->schema->encoding == "jsonschema",
            "schema description changed"
        );
        require(
            std::string_view(
                reinterpret_cast<const char*>(it->schema->data.data()),
                it->schema->data.size()
            ) == schema_data,
            "schema bytes changed"
        );
        require(
            it->message.logTime == log_time && it->message.publishTime == publish_time,
            "nanosecond timestamps changed"
        );
        require(it->message.sequence == 42, "source sequence changed");
        require(
            std::string_view(
                reinterpret_cast<const char*>(it->message.data),
                it->message.dataSize
            ) == payload,
            "JSON bytes changed"
        );

        ++it;
        require(it != messages.end(), "raw message missing");
        require(
            it->channel->topic == "/sensor/raw" && it->channel->schemaId == 0 && !it->schema,
            "schemaless channel was changed"
        );
        require(
            it->message.logTime == log_time + 1 && it->message.publishTime == log_time + 1,
            "publish time fallback changed"
        );
        require(
            it->message.dataSize == raw.size() && it->message.data[0] == std::byte{0x00} &&
                it->message.data[1] == std::byte{0xff},
            "opaque bytes changed"
        );
        require(
            ++it == messages.end() && messages.status().ok(),
            "unexpected messages or read error"
        );
    }

    /// @brief 已存在同名文件时 open 必须失败。
    /// @details 错误带 operation="open" 和原路径，且原文件字节数不变。失败意味着会话可能覆盖
    ///          旧产物。本用例复用 test_roundtrip 写出的文件，main 中的调用顺序不能调换。
    void test_existing_file(const std::filesystem::path& directory) {
        const auto           path         = directory / "roundtrip.mcap";
        const auto           bytes_before = std::filesystem::file_size(path);
        robot_mcap::McapFile writer;
        const auto           status = writer.open(path);
        require(
            !status.ok() && status.operation == "open" && status.path == path,
            "existing output was not rejected with a path"
        );
        require(
            std::filesystem::file_size(path) == bytes_before,
            "existing output was overwritten"
        );
    }

    /// @brief 析构未 finish() 的 McapFile 不能发布完整文件。
    /// @details 上游 reader 要么打不开，要么读不到 Summary。正常结束进程和磁盘上格式完整是
    ///          两回事，这条守住后者。同时覆盖写入参数边界：nullptr 加非零长度必须拒绝，零长度
    ///          载荷允许并以空指针写入。
    void test_unfinished_file(const std::filesystem::path& directory) {
        const auto path = directory / "unfinished-test.mcap";
        std::filesystem::remove(path);
        {
            robot_mcap::McapFile writer;
            require(writer.open(path));
            robot_mcap::ChannelId id = 0;
            require(writer.register_channel({"/unfinished", "raw", std::nullopt}, id));
            require(
                !writer.write(id, {42, std::nullopt, nullptr, 1, 0, std::nullopt}).ok(),
                "null payload with a nonzero length was accepted"
            );
            require(writer.write(id, {42, std::nullopt, nullptr, 0, 0, std::nullopt}));
        }
        mcap::McapReader reader;
        require(
            !reader.open(path.string()).ok() ||
                !reader.readSummary(mcap::ReadSummaryMethod::NoFallbackScan).ok(),
            "destructor unexpectedly published a complete file"
        );
    }

    /// @brief 上游 MCAP 的字符串字段要求合法 UTF-8。
    /// @details 这里覆盖孤立续字节、过长编码、代理区码点、超出 U+10FFFF 和截断序列，分别打在
    ///          topic、message encoding、schema name 和 schema encoding 上；失败的注册不能
    ///          消耗 channel ID。合法中文 topic 和 emoji schema 名必须保留；schema data 是原始
    ///          字节，允许非 UTF-8（示例用 "\xff"），只有名称和编码按文本校验。非法值被接受会
    ///          让 MCAP 带无效 UTF-8，合法值被误拒则无谓限制命名。
    void test_mcap_strings(const std::filesystem::path& directory) {
        const auto path = directory / "utf8-test.mcap";
        std::filesystem::remove(path);
        robot_mcap::McapFile writer;
        require(writer.open(path));
        robot_mcap::ChannelId id = 0;
        for (const auto* invalid :
             {"\x80", "\xc0\x80", "\xe0\x80\x80", "\xed\xa0\x80", "\xf4\x90\x80\x80", "\xe4\xb8"}) {
            require(
                !writer.register_channel({invalid, "raw", std::nullopt}, id).ok(),
                "invalid UTF-8 topic was accepted"
            );
        }
        require(
            !writer.register_channel({"/raw", "\xff", std::nullopt}, id).ok(),
            "invalid UTF-8 message encoding was accepted"
        );
        require(
            !writer.register_channel({"/raw", "raw", robot_mcap::SchemaSpec{"\xff", "raw", ""}}, id)
                 .ok(),
            "invalid UTF-8 schema name was accepted"
        );
        require(
            !writer.register_channel({"/raw", "raw", robot_mcap::SchemaSpec{"Raw", "\xff", ""}}, id)
                 .ok(),
            "invalid UTF-8 schema encoding was accepted"
        );
        require(writer.register_channel(
            {u8"/\u6e29\u5ea6", "raw", robot_mcap::SchemaSpec{u8"\U0001f321", "raw", "\xff"}},
            id
        ));
        require(id == 1, "invalid registrations consumed channel IDs");
        require(writer.finish());
    }

    /// @brief 路径中间嵌入 NUL 时原生文件 API 会静默截断到前缀。
    /// @details open 必须在创建任何文件之前拒绝，且不能在截断后的路径留下文件，否则产物会落到
    ///          错误位置。
    void test_embedded_nul_path(const std::filesystem::path& directory) {
        const auto prefix = directory / "nul-test.mcap";
        std::filesystem::remove(prefix);
        auto invalid = prefix.native();
        invalid.push_back(std::filesystem::path::value_type{});
        invalid += std::filesystem::path(".unexpected").native();
        robot_mcap::McapFile writer;
        require(
            !writer.open(std::filesystem::path(invalid)).ok(),
            "embedded NUL in path was accepted"
        );
        require(!std::filesystem::exists(prefix), "writer created a file at the truncated path");
    }

}  // namespace

/// @brief 测试入口。
/// @param argc 参数个数。
/// @param argv 参数数组。
/// @return 成功返回 0，失败返回 1。
int main(int argc, char** argv) {
    try {
        require(argc == 2, "expected a test output directory");
        /// @note 顺序有依赖：test_existing_file 使用 test_roundtrip 留下的文件。
        test_roundtrip(argv[1]);
        test_existing_file(argv[1]);
        test_unfinished_file(argv[1]);
        test_mcap_strings(argv[1]);
        test_embedded_nul_path(argv[1]);
    } catch (const std::exception& error) {
        std::cerr << error.what() << '\n';
        return 1;
    }
    return 0;
}
