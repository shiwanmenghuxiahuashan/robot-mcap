#pragma once

#include "robot_mcap/plugin_runtime.hpp"
#include "robot_mcap/recording_flow.hpp"
#include "robot_mcap/types.hpp"

#include <cstddef>
#include <cstdint>
#include <memory>
#include <optional>
#include <string>
#include <utility>
#include <vector>

namespace robot_mcap_test {

// 确定性 mock 数据源。测试和 benchmark 共用这份配置和载荷公式。测试侧另写
// 一份期望公式，避免拿被测路径自己的输出当期望值。
struct MockSourceConfig {
  std::string plugin_id = "mock.source";
  std::string topic = "/mock/telemetry";
  std::string message_encoding = "cdr";
  std::optional<robot_mcap::SchemaSpec> schema;
  std::uint32_t message_count = 2048;
  std::size_t payload_size = 128;
  std::uint64_t start_log_time_ns = 1'000'000'000;
  std::uint64_t log_time_step_ns = 1'000'000;
  std::uint64_t publish_time_offset_ns = 7;
  // 非连续序号能发现“按写入顺序重新编号”的实现错误。
  std::uint32_t sequence_stride = 3;
  std::uint32_t sequence_offset = 7;
  robot_mcap::PublishTimePolicy publish_time_policy =
      robot_mcap::PublishTimePolicy::PerMessage;
  bool submit_owned = true;
};

// 载荷至少 4 字节，前 4 字节写序号的小端编码，其余字节用固定模式。
inline std::vector<std::byte> mock_payload(std::uint32_t sequence, std::size_t size) {
  std::vector<std::byte> payload(size < 4 ? 4 : size, std::byte{0xA5});
  for (std::size_t index = 0; index < 4; ++index) {
    payload[index] = static_cast<std::byte>((sequence >> (8 * index)) & 0xFFU);
  }
  return payload;
}

inline std::uint64_t mock_log_time(const MockSourceConfig& config, std::uint32_t index) {
  return config.start_log_time_ns +
         static_cast<std::uint64_t>(index) * config.log_time_step_ns;
}

inline std::uint32_t mock_wire_sequence(const MockSourceConfig& config,
                                        std::uint32_t index) {
  return config.sequence_offset + index * config.sequence_stride;
}

class MockSourcePlugin final : public robot_mcap::IPlugin {
public:
  explicit MockSourcePlugin(MockSourceConfig config) : config_(std::move(config)) {}

  robot_mcap::PluginDescriptor describe() const override {
    robot_mcap::PluginDescriptor descriptor;
    descriptor.id = config_.plugin_id;
    descriptor.requires = {
        robot_mcap::require_service<robot_mcap::IMessageSink>("IMessageSink"),
        robot_mcap::require_service<robot_mcap::IRecordingStatus>("IRecordingStatus"),
    };
    return descriptor;
  }

  void apply(robot_mcap::Context& context, robot_mcap::Scope&) override {
    sink_ = context.require<robot_mcap::IMessageSink>();
    status_ = context.require<robot_mcap::IRecordingStatus>();
  }

  robot_mcap::Status activate() override {
    if (!status_->recording()) {
      return {"mock_activate", {}, "recording flow is not started"};
    }
    if (config_.payload_size < 4) {
      return {"mock_activate", {}, "payload_size must be at least 4 bytes"};
    }
    const robot_mcap::ChannelSpec channel_spec{config_.topic, config_.message_encoding,
                                               config_.schema,
                                               config_.publish_time_policy};
    const robot_mcap::Status registered = sink_->register_channel(channel_spec, channel_);
    if (!registered.ok()) {
      return registered;
    }
    const bool with_publish_time =
        config_.publish_time_policy != robot_mcap::PublishTimePolicy::LogTimeOnly;
    // 同步提交即可覆盖录制契约，测试不需要额外的生产线程。
    for (std::uint32_t index = 0; index < config_.message_count; ++index) {
      const std::uint32_t sequence = mock_wire_sequence(config_, index);
      auto payload = mock_payload(sequence, config_.payload_size);
      const std::uint64_t log_time = mock_log_time(config_, index);
      const std::optional<std::uint64_t> publish_time =
          with_publish_time
              ? std::optional<std::uint64_t>(log_time + config_.publish_time_offset_ns)
              : std::nullopt;
      if (config_.submit_owned) {
        robot_mcap::OwnedMessage message;
        message.log_time_ns = log_time;
        message.publish_time_ns = publish_time;
        message.sequence = sequence;
        message.data = std::move(payload);
        const robot_mcap::SubmitResult submitted =
            sink_->submit_owned(channel_, std::move(message));
        if (!submitted.ok()) {
          return submitted.status;
        }
      } else {
        const robot_mcap::MessageView view{log_time, publish_time, payload.data(),
                                           payload.size(), sequence, std::nullopt};
        const robot_mcap::SubmitResult submitted = sink_->submit_copy(channel_, view);
        if (!submitted.ok()) {
          return submitted.status;
        }
      }
    }
    return {};
  }

private:
  MockSourceConfig config_;
  std::shared_ptr<robot_mcap::IMessageSink> sink_;
  std::shared_ptr<robot_mcap::IRecordingStatus> status_;
  robot_mcap::ChannelId channel_ = 0;
};

}  // namespace robot_mcap_test
