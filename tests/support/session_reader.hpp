#pragma once

/// @file
/// @brief 测试侧共享的 MCAP 读回。
/// @details record_replay_test、recorder_lifecycle_test 和 core_bench 都用它把落盘结果还原
///          成消息列表。这里刻意使用上游 mcap::McapReader 而不是本仓库的写入器，读回字节才能
///          独立证明适配层没有篡改内容。只遍历 Message 记录，不解析 manifest、timing 旁路或
///          目录结构。关键不变量：返回顺序是文件内物理 Message 顺序（上游默认 FileOrder），
///          打开或迭代失败统一抛异常，不返回半截结果。

#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <mcap/reader.hpp>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

namespace robot_mcap_test {

    /// @brief 测试侧读回的一条消息。
    /// @details 字段对应 v1 会话契约，测试用它比对录制产物。无 Schema 的通道 schema_* 为空；
    ///          schema_data 按原始字节搬运，不保证是合法 UTF-8。data 为空表示零长度载荷，不区分
    ///          空指针。
    struct RecordedMessage {
        std::string            topic;             ///< topic 名。
        std::string            encoding;          ///< 消息编码。
        std::string            schema_name;       ///< Schema 名。
        std::string            schema_encoding;   ///< Schema 编码。
        std::string            schema_data;       ///< Schema 原文。
        std::uint64_t          log_time     = 0;  ///< log time。
        std::uint64_t          publish_time = 0;  ///< publish time。
        std::uint32_t          sequence     = 0;  ///< sequence。
        std::vector<std::byte> data;              ///< 载荷字节。
    };

    /// @brief 用上游 reader 读取一个 MCAP 文件。
    /// @details 打开或迭代失败都抛异常，测试不用在每个调用点重复检查 mcap::Status。
    /// @pre path 指向一个可读的 MCAP。截断的 .partial 可能 open 成功、迭代到断点才失败，所以
    ///      循环结束后必须检查 view.status()，不能只看已读条数。
    /// @note 消息按文件内物理顺序返回，不做时间排序；通道和 Schema 信息随每条消息带出。
    /// @param path MCAP 文件路径。
    /// @return 按物理顺序排列的消息列表。
    inline std::vector<RecordedMessage> read_messages(const std::filesystem::path& path) {
        mcap::McapReader reader;
        const auto       opened = reader.open(path.string());
        if (!opened.ok()) {
            throw std::runtime_error("reader open failed: " + opened.message);
        }
        std::vector<RecordedMessage> messages;
        auto                         view = reader.readMessages();
        for (auto iterator = view.begin(); iterator != view.end(); ++iterator) {
            RecordedMessage message;
            message.topic    = iterator->channel->topic;
            message.encoding = iterator->channel->messageEncoding;
            if (iterator->schema) {
                message.schema_name     = iterator->schema->name;
                message.schema_encoding = iterator->schema->encoding;
                if (!iterator->schema->data.empty()) {
                    /// @note 上游 reader 把 schema data 暴露为 ByteArray，这里按原始字节搬进
                    ///       string，不假设它是合法 UTF-8。
                    message.schema_data.assign(
                        reinterpret_cast<const char*>(iterator->schema->data.data()),
                        iterator->schema->data.size()
                    );
                }
            }
            message.log_time     = iterator->message.logTime;
            message.publish_time = iterator->message.publishTime;
            message.sequence     = iterator->message.sequence;
            if (iterator->message.dataSize > 0) {
                message.data.assign(
                    iterator->message.data,
                    iterator->message.data + iterator->message.dataSize
                );
            }
            messages.push_back(std::move(message));
        }
        if (!view.status().ok()) {
            throw std::runtime_error("reader iteration failed: " + view.status().message);
        }
        reader.close();
        return messages;
    }

}  // namespace robot_mcap_test
