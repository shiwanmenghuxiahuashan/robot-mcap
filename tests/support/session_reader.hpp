#pragma once

#include <mcap/reader.hpp>

#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

namespace robot_mcap_test {

// 测试侧读回的一条消息。字段对应 v1 会话契约，测试用它比对录制产物。
struct RecordedMessage {
  std::string topic;
  std::string encoding;
  std::string schema_name;
  std::string schema_encoding;
  std::string schema_data;
  std::uint64_t log_time = 0;
  std::uint64_t publish_time = 0;
  std::uint32_t sequence = 0;
  std::vector<std::byte> data;
};

// 用上游 reader 读取一个 MCAP 文件。打开或迭代失败都抛异常，测试不用在每个
// 调用点重复检查 mcap::Status。
inline std::vector<RecordedMessage> read_messages(const std::filesystem::path& path) {
  mcap::McapReader reader;
  const auto opened = reader.open(path.string());
  if (!opened.ok()) {
    throw std::runtime_error("reader open failed: " + opened.message);
  }
  std::vector<RecordedMessage> messages;
  auto view = reader.readMessages();
  for (auto iterator = view.begin(); iterator != view.end(); ++iterator) {
    RecordedMessage message;
    message.topic = iterator->channel->topic;
    message.encoding = iterator->channel->messageEncoding;
    if (iterator->schema) {
      message.schema_name = iterator->schema->name;
      message.schema_encoding = iterator->schema->encoding;
      if (!iterator->schema->data.empty()) {
        // 上游 reader 把 schema data 暴露为 ByteArray，会话契约里它是文本。
        message.schema_data.assign(
            reinterpret_cast<const char*>(iterator->schema->data.data()),
            iterator->schema->data.size());
      }
    }
    message.log_time = iterator->message.logTime;
    message.publish_time = iterator->message.publishTime;
    message.sequence = iterator->message.sequence;
    if (iterator->message.dataSize > 0) {
      message.data.assign(iterator->message.data,
                          iterator->message.data + iterator->message.dataSize);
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
