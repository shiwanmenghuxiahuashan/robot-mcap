/// @file
/// @brief documents.hpp 的 v1 文本实现：手写 JSON，不依赖第三方库，保证输出稳定、可逐字节比对。
/// @details 所有字符串都经过 json_string() 转义，非法 UTF-8 替换为 U+FFFD，因此数据源给出坏文本时
///          落盘文件仍是合法 UTF-8 JSON。
///          字段名、取值字符串和 null 规则来自 docs/contracts/session-v1.md，是外部读取端契约；
///          这里的格式化顺序不是契约，但改名、改可空性或改时间编码方式会破坏读取端和夹具测试。

#include "session/documents.hpp"

#include <cstddef>
#include <string>
#include <string_view>

#include "common/sha256.hpp"

namespace robot_mcap::detail {
    namespace {

        /// @note 把一段任意字节序列序列化为 JSON 字符串。非法 UTF-8 用 U+FFFD 替换而不是原样输出，
        ///       否则进程外读取器会拒绝整个清单。校验拒绝超长编码（0xC0/0xC1）、UTF-16 代理区
        ///       U+D800..U+DFFF、超出 U+10FFFF 的码点，保证输出永远是合法 UTF-8。
        ///       ASCII 分支同时转义引号、反斜杠、常见控制字符，其余 < 0x20 的字节写成 \u00XX。
        std::string json_string(std::string_view value) {
            static constexpr char kHex[] = "0123456789abcdef";
            std::string           out;
            out.reserve(value.size() + 2);
            out.push_back('"');
            for (std::size_t index = 0; index < value.size();) {
                const auto byte = static_cast<unsigned char>(value[index]);
                if (byte < 0x80) {
                    switch (byte) {
                        case '"':
                            out += "\\\"";
                            break;
                        case '\\':
                            out += "\\\\";
                            break;
                        case '\b':
                            out += "\\b";
                            break;
                        case '\f':
                            out += "\\f";
                            break;
                        case '\n':
                            out += "\\n";
                            break;
                        case '\r':
                            out += "\\r";
                            break;
                        case '\t':
                            out += "\\t";
                            break;
                        default:
                            if (byte < 0x20) {
                                out += "\\u00";
                                out.push_back(kHex[(byte >> 4) & 0x0fU]);
                                out.push_back(kHex[byte & 0x0fU]);
                            } else {
                                out.push_back(static_cast<char>(byte));
                            }
                            break;
                    }
                    ++index;
                    continue;
                }

                std::size_t length = 0;
                if (byte >= 0xc2U && byte <= 0xdfU) {
                    length = 2;
                } else if (byte >= 0xe0U && byte <= 0xefU) {
                    length = 3;
                } else if (byte >= 0xf0U && byte <= 0xf4U) {
                    length = 4;
                }
                bool valid = length != 0 && index + length <= value.size();
                if (valid) {
                    const auto second = static_cast<unsigned char>(value[index + 1]);
                    if ((byte == 0xe0U && second < 0xa0U) || (byte == 0xedU && second >= 0xa0U) ||
                        (byte == 0xf0U && second < 0x90U) || (byte == 0xf4U && second >= 0x90U)) {
                        valid = false;
                    }
                    for (std::size_t offset = 1; valid && offset < length; ++offset) {
                        const auto continuation = static_cast<unsigned char>(value[index + offset]);
                        if (continuation < 0x80U || continuation > 0xbfU) {
                            valid = false;
                        }
                    }
                }
                if (valid) {
                    out.append(value.data() + index, length);
                    index += length;
                } else {
                    out += "\xef\xbf\xbd";  // U+FFFD replacement character.
                    ++index;
                }
            }
            out.push_back('"');
            return out;
        }

        /// @note 计数类字段写成 JSON 数字；未知写 null。契约要求计数是非负安全整数。
        std::string optional_count(const std::optional<std::uint64_t>& value) {
            return value ? std::to_string(*value) : "null";
        }

        /// @note 64 位时间值写成十进制字符串，避免 JSON 数字在 JS 等读取端丢失精度（契约第 1 节）。
        ///       走 json_string 只是沿用统一的引号处理，数字内容本身不会被转义。
        std::string optional_time(const std::optional<std::uint64_t>& value) {
            return value ? json_string(std::to_string(*value)) : "null";
        }

        /// @note 把枚举映射成契约里固定的 wire 名称（契约第 3 节）。switch 已覆盖全部枚举值，
        ///       末尾的兜底 return 是防御性的：将来新增枚举而忘记更新这里时，会静默写成
        ///       log_time_only，读取端无法区分，属于需要 review 的改动。
        std::string policy_string(PublishTimePolicy policy) {
            switch (policy) {
                case PublishTimePolicy::SourceRequired:
                    return "source_required";
                case PublishTimePolicy::LogTimeOnly:
                    return "log_time_only";
                case PublishTimePolicy::PerMessage:
                    return "per_message";
            }
            return "log_time_only";
        }

        /// @note durability.requested_mode 只有 close 和 sync 两个 wire 值（契约第 4 节）。
        std::string duration_mode_string(DurabilityMode mode) {
            return mode == DurabilityMode::Sync ? "sync" : "close";
        }

        /// @note 清单路径必须是相对会话根、以 '/' 分隔的路径（契约第 1 节）。当前每会话只有一卷，
        ///       文件都在会话根下，取 filename 即可；generic_string() 在 Windows 上也输出 '/'。
        ///       若将来引入子目录或多卷布局，这里会把不同卷压成同名，必须改成相对路径。
        std::string file_name(const std::filesystem::path& path) {
            return path.filename().generic_string();
        }

    }  // namespace

    /// @brief 渲染 recording-config.json。
    /// @details 快照记录的是构建和启动时的实际选项，不是可调参数：compression、chunking
    ///          等对应当前 McapFile 的单卷不压缩配置。新增写入选项时要同步这里，否则快照
    ///          会与实际写入行为不符，读取端无法复现会话。
    ///          schema_version 是整数 1，不是字符串（契约第 1 节）。
    std::string render_config_json(const ConfigSnapshot& snapshot) {
        std::string out;
        out += "{\n";
        out += "  \"schema_version\": 1,\n";
        out += "  \"session_id\": " + json_string(snapshot.session_id) + ",\n";
        out += "  \"writer\": {\n";
        out += "    \"version\": " + json_string(snapshot.writer_version) + ",\n";
        /// @note 通用核心固定写空 profile；03-ros2 夹具里的 "ros2" profile 当前没有代码
        ///       生成，契约第 5 节要求的适配层写入尚未实现。
        out += "    \"profile\": \"\",\n";
        out += "    \"chunk_size_bytes\": " + std::to_string(snapshot.chunk_size_bytes) + ",\n";
        out += "    \"compression\": \"none\",\n";
        out += "    \"chunk_crc\": true,\n";
        out += "    \"chunking\": true,\n";
        out += "    \"message_index\": true,\n";
        out += "    \"chunk_index\": true,\n";
        out += "    \"summary\": true,\n";
        out += "    \"rotate\": false\n";
        out += "  },\n";
        out += "  \"durability_mode\": " +
               json_string(duration_mode_string(snapshot.durability_mode)) + ",\n";
        /// @note queue_byte_limit 是契约必需字段之外的附加字段，读取端按第 1 节允许忽略。
        out += "  \"queue_byte_limit\": " + std::to_string(snapshot.queue_byte_limit) + ",\n";
        /// @note 通用核心不认识 ROS 2，adapter 固定写 null；03-ros2 夹具里的 adapter 对象
        ///       不由本渲染器产生，当前仓库也没有改写配置快照的路径。
        out += "  \"adapter\": null\n";
        out += "}\n";
        return out;
    }

    /// @brief 按契约第 4 节渲染完整清单。
    /// @details 字段名、取值字符串和 null 语义是磁盘契约；缩进和字段顺序不是契约，读取端
    ///          按字段名解析。files 目前固定一项（每会话单卷），channels 可以为空（会话内
    ///          从未注册通道）。所有路径都写成相对会话根的裸文件名。
    std::string render_manifest_json(const ManifestInput& input) {
        std::string out;
        out += "{\n";
        out += "  \"schema_version\": 1,\n";
        out += "  \"session_id\": " + json_string(input.session_id) + ",\n";
        /// @note 顶层 state 只有 finalized/failed 两种；活动录制不发布终态清单。
        out +=
            "  \"state\": " + json_string(input.session_finalized ? "finalized" : "failed") + ",\n";
        out += "  \"files\": [\n";
        /// @note files[].state 三态：已 rename → finalized；存在但未完成 → partial；
        ///       无法确认文件存在 → unknown（契约第 4 节）。未知统计字段另按 nullopt 写成
        ///       null。
        const std::string file_state =
            input.data.finalized ? "finalized" : (input.data.present ? "partial" : "unknown");
        out += "    {\n";
        out += "      \"path\": " + json_string(file_name(input.data.path)) + ",\n";
        out += "      \"state\": " + json_string(file_state) + ",\n";
        out += "      \"bytes\": " + optional_count(input.data.bytes) + ",\n";
        out += "      \"message_count\": " + optional_count(input.data.message_count) + ",\n";
        out +=
            "      \"first_log_time_ns\": " + optional_time(input.data.first_log_time_ns) + ",\n";
        out += "      \"last_log_time_ns\": " + optional_time(input.data.last_log_time_ns) + ",\n";
        if (input.timing.present) {
            /// @note 旁路条目：只有写过行才出现；未 rename 或数据卷未完成写 partial，哈希缺失写
            ///       unknown。读取端只有看到 finalized 才能把行数与摘要当作完整证据
            ///       （契约第 3 节）。
            const std::string timing_state =
                !input.timing.sha256 ? "unknown"
                                     : (input.timing.finalized ? "finalized" : "partial");
            out += "      \"timing\": {\n";
            out += "        \"path\": " + json_string(file_name(input.timing.path)) + ",\n";
            out += "        \"row_count\": " + std::to_string(input.timing.row_count) + ",\n";
            out += "        \"sha256\": " +
                   (input.timing.sha256 ? json_string(*input.timing.sha256) : std::string("null")) +
                   ",\n";
            out += "        \"state\": " + json_string(timing_state) + "\n";
            out += "      }\n";
        } else {
            out += "      \"timing\": null\n";
        }
        out += "    }\n";
        out += "  ],\n";

        /// @note channels 是实际注册结果，顺序即注册顺序；channel_id 由 MCAP 分配并在数据卷内唯一。
        out += "  \"channels\": [";
        if (input.channels.empty()) {
            out += "],\n";
        } else {
            out += "\n";
            for (std::size_t index = 0; index < input.channels.size(); ++index) {
                const auto& channel = input.channels[index];
                out += "    {\n";
                /// @note 单卷布局下所有通道都配同一个数据文件；多卷时必须换成各自的相对路径，
                ///       否则读取端无法确定通道属于哪一卷。
                out += "      \"file_path\": " + json_string(file_name(input.data.path)) + ",\n";
                out += "      \"channel_id\": " + std::to_string(channel.first) + ",\n";
                out += "      \"topic\": " + json_string(channel.second.topic) + ",\n";
                out +=
                    "      \"message_encoding\": " + json_string(channel.second.message_encoding) +
                    ",\n";
                if (channel.second.schema) {
                    out += "      \"schema\": {\n";
                    out += "        \"name\": " + json_string(channel.second.schema->name) + ",\n";
                    out += "        \"encoding\": " + json_string(channel.second.schema->encoding) +
                           ",\n";
                    /// @note 摘要针对原始 Schema 字节，不是转义后的 JSON 文本；读取端据此比对内容。
                    out += "        \"sha256\": " +
                           json_string(sha256_hex(channel.second.schema->data)) + "\n";
                    out += "      },\n";
                } else {
                    out += "      \"schema\": null,\n";
                }
                out += "      \"publish_time_policy\": " +
                       json_string(policy_string(channel.second.publish_time_policy)) + "\n";
                out += (index + 1 == input.channels.size()) ? "    }\n" : "    },\n";
            }
            out += "  ],\n";
        }

        /// @note 统计在停止时冻结（见 recorder_writer.cpp），冻结后提交的消息不计入本清单。
        ///       finalized_messages 为 null 表示最终落盘总量无法确认，而不是 0 条。
        out += "  \"statistics\": {\n";
        out += "    \"accepted\": " + std::to_string(input.statistics.accepted) + ",\n";
        out += "    \"rejected\": " + std::to_string(input.statistics.rejected) + ",\n";
        out += "    \"writer_processed\": " + std::to_string(input.statistics.writer_processed) +
               ",\n";
        out +=
            "    \"finalized_messages\": " + optional_count(input.statistics.finalized_messages) +
            "\n";
        out += "  },\n";
        /// @note confirmation 只表示“看停止结果”：清单在最后一次目录 sync 之前发布，
        ///       因此文件存在不能证明 sync 已确认（契约第 4 节）。
        out += "  \"durability\": {\n";
        out +=
            "    \"requested_mode\": " + json_string(duration_mode_string(input.durability_mode)) +
            ",\n";
        out +=
            "    \"confirmation\": " +
            json_string(
                input.durability_mode == DurabilityMode::Sync ? "see_stop_result" : "not_requested"
            ) +
            "\n";
        out += "  },\n";
        /// @note 核心不写 ROS 2 适配结果：适配层在元数据就绪后用 ros2_metadata.cpp 原子改写这两个
        ///       字段。改写前清单保持自洽，state 为 not_requested，metadata_path 为 null。
        out += "  \"ros2_replay\": {\n";
        out += "    \"state\": \"not_requested\",\n";
        out += "    \"metadata_path\": null\n";
        out += "  },\n";
        /// @note 固定为会话根下的裸文件名，不含目录分隔符（契约第 1、4 节）。
        out += "  \"config_path\": " + json_string(kConfigFileName) + ",\n";

        /// @note diagnostics 可以为空数组；topic/log_time_ns 缺失时写 null，其余字段必填。
        out += "  \"diagnostics\": [";
        if (input.diagnostics.empty()) {
            out += "]\n";
        } else {
            out += "\n";
            for (std::size_t index = 0; index < input.diagnostics.size(); ++index) {
                const auto& diagnostic = input.diagnostics[index];
                out += "    {\n";
                out += "      \"code\": " + json_string(diagnostic.code) + ",\n";
                out += "      \"severity\": " + json_string(diagnostic.severity) + ",\n";
                out += "      \"topic\": " +
                       (diagnostic.topic ? json_string(*diagnostic.topic) : std::string("null")) +
                       ",\n";
                out += "      \"log_time_ns\": " + optional_time(diagnostic.log_time_ns) + ",\n";
                out += "      \"detail\": " + json_string(diagnostic.detail) + ",\n";
                out += "      \"action\": " + json_string(diagnostic.action) + "\n";
                out += "    }";
                out += (index + 1 == input.diagnostics.size()) ? "\n" : ",\n";
            }
            out += "  ]\n";
        }
        out += "}\n";
        return out;
    }

    /// @brief 一行一个紧凑 JSON 对象，键顺序固定，行尾是 '\n'（契约第 3 节）。
    /// @details message_ordinal 和 channel_id 写 JSON 数字；source_clock.value 写十进制
    ///          字符串以保留原始 64 位整数。行格式是磁盘契约：字段名或编码方式变了，读取端
    ///          和 test_timing_fixture 的逐字节比较都会失败。
    std::string render_timing_row(
        std::uint64_t                     ordinal,
        ChannelId                         channel,
        bool                              publish_time_fallback,
        const std::optional<SourceClock>& source_clock
    ) {
        std::string line =
            "{\"message_ordinal\":" + std::to_string(ordinal) +
            ",\"channel_id\":" + std::to_string(channel) +
            ",\"publish_time_fallback\":" + (publish_time_fallback ? "true" : "false") +
            ",\"source_clock\":";
        /// @note 时钟对象原样保存值、单位、含义和纪元描述；核心不据此推导 publish_time_ns。
        if (source_clock) {
            line += "{\"clock_id\":" + json_string(source_clock->clock_id) +
                    ",\"value\":" + json_string(std::to_string(source_clock->value)) +
                    ",\"unit\":" + json_string(source_clock->unit) +
                    ",\"meaning\":" + json_string(source_clock->meaning) +
                    ",\"epoch\":" + json_string(source_clock->epoch) + "}";
        } else {
            line += "null";
        }
        line += "}\n";
        return line;
    }

}  // namespace robot_mcap::detail
