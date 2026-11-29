#include "robot_mcap/plugin_runtime.hpp"
#include "robot_mcap/recorder.hpp"
#include "robot_mcap/recording_flow.hpp"

#include "support/mock_source.hpp"
#include "support/session_reader.hpp"

#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <iterator>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

namespace {

using robot_mcap_test::RecordedMessage;

constexpr std::uint32_t kDirectMessages = 4096;
constexpr std::size_t kDirectPayloadBytes = 256;
constexpr std::uint32_t kRuntimeMessages = 2048;
constexpr std::size_t kRuntimePayloadBytes = 128;
constexpr std::uint64_t kStartLogTimeNs = 1'000'000'000;
constexpr std::uint64_t kLogTimeStepNs = 1'000'000;
constexpr std::uint64_t kPublishTimeOffsetNs = 7;
constexpr std::uint32_t kSequenceStride = 3;
constexpr std::uint32_t kSequenceOffset = 7;
// 队列预算大于单个场景的总载荷，避免把吞吐测试变成 QueueFull 测试。
constexpr std::uint64_t kQueueByteLimit = 8ULL * 1024 * 1024;

#define CHECK(condition)                                                                  \
  do {                                                                                    \
    if (!(condition)) {                                                                   \
      throw std::runtime_error(std::string(__FILE__) + ":" + std::to_string(__LINE__) +   \
                               ": check failed: " #condition);                            \
    }                                                                                     \
  } while (false)

void check_ok(const robot_mcap::Status& status) {
  if (!status.ok()) {
    throw std::runtime_error(status.operation + " " + status.path.string() + ": " +
                             status.detail);
  }
}

#define CHECK_OK(expression) check_ok(expression)

void check_submit(const robot_mcap::SubmitResult& result) {
  if (!result.ok()) {
    throw std::runtime_error(result.status.operation + " " +
                             result.status.path.string() + ": " + result.status.detail);
  }
}

#define CHECK_SUBMIT(expression) check_submit(expression)

// 期望值与 mock 源分开实现。两份公式出现分歧时，测试会失败，而不是自己证明自己。
std::vector<std::byte> expected_payload(std::uint32_t sequence, std::size_t size) {
  std::vector<std::byte> payload(size < 4 ? 4 : size, std::byte{0xA5});
  for (std::size_t index = 0; index < 4; ++index) {
    payload[index] = static_cast<std::byte>((sequence >> (8 * index)) & 0xFFU);
  }
  return payload;
}

std::uint64_t expected_log_time(std::uint32_t index) {
  return kStartLogTimeNs + static_cast<std::uint64_t>(index) * kLogTimeStepNs;
}

std::uint64_t expected_publish_time(std::uint32_t index) {
  return expected_log_time(index) + kPublishTimeOffsetNs;
}

std::uint32_t expected_wire_sequence(std::uint32_t index) {
  return kSequenceOffset + index * kSequenceStride;
}

robot_mcap::SchemaSpec mock_schema() {
  return {"robot_mcap_test/MockTelemetry", "ros2msg",
          "uint32 sequence\nuint8[] payload\n"};
}

robot_mcap::ChannelSpec mock_channel() {
  return {"/mock/telemetry", "cdr", mock_schema(),
          robot_mcap::PublishTimePolicy::PerMessage};
}

void check_message(const RecordedMessage& message, std::uint32_t sequence,
                   std::size_t payload_size) {
  const auto schema = mock_schema();
  CHECK(message.topic == "/mock/telemetry");
  CHECK(message.encoding == "cdr");
  CHECK(message.schema_name == schema.name);
  CHECK(message.schema_encoding == schema.encoding);
  CHECK(message.schema_data == schema.data);
  const std::uint32_t wire_sequence = expected_wire_sequence(sequence);
  CHECK(message.log_time == expected_log_time(sequence));
  CHECK(message.publish_time == expected_publish_time(sequence));
  CHECK(message.sequence == wire_sequence);
  CHECK(message.data == expected_payload(wire_sequence, payload_size));
}

std::string read_text(const std::filesystem::path& path) {
  std::ifstream input(path, std::ios::binary);
  if (!input) {
    throw std::runtime_error("cannot read " + path.string());
  }
  return std::string(std::istreambuf_iterator<char>(input),
                     std::istreambuf_iterator<char>());
}

// manifest 的完整解析由 recorder_lifecycle 覆盖。这里在集成层做冒烟检查，
// 防止零字节或丢失关键字段的清单被当成可用会话。
void check_manifest(const std::filesystem::path& session, std::uint64_t messages) {
  const auto manifest = read_text(session / "manifest.json");
  CHECK(manifest.find("\"state\": \"finalized\"") != std::string::npos);
  CHECK(manifest.find("\"message_count\": " + std::to_string(messages)) !=
        std::string::npos);
  CHECK(manifest.find("\"accepted\": " + std::to_string(messages)) != std::string::npos);
  CHECK(manifest.find("\"topic\": \"/mock/telemetry\"") != std::string::npos);
  CHECK(manifest.find("\"name\": \"robot_mcap_test/MockTelemetry\"") !=
        std::string::npos);
  CHECK(manifest.find("\"publish_time_policy\": \"per_message\"") != std::string::npos);
  CHECK(std::filesystem::file_size(session / "recording-config.json") > 0);
}

void check_same_stream(const std::vector<RecordedMessage>& first,
                       const std::vector<RecordedMessage>& second) {
  CHECK(first.size() == second.size());
  for (std::size_t index = 0; index < first.size(); ++index) {
    CHECK(first[index].topic == second[index].topic);
    CHECK(first[index].encoding == second[index].encoding);
    CHECK(first[index].schema_name == second[index].schema_name);
    CHECK(first[index].schema_encoding == second[index].schema_encoding);
    CHECK(first[index].schema_data == second[index].schema_data);
    CHECK(first[index].log_time == second[index].log_time);
    CHECK(first[index].publish_time == second[index].publish_time);
    CHECK(first[index].sequence == second[index].sequence);
    CHECK(first[index].data == second[index].data);
  }
}

std::filesystem::path record_direct(const std::filesystem::path& root, bool owned,
                                    const std::string& name) {
  const auto parent = root / name;
  std::filesystem::create_directories(parent);
  robot_mcap::RecorderOptions options;
  options.parent_directory = parent;
  options.session_id = "session";
  options.queue_byte_limit = kQueueByteLimit;
  robot_mcap::Recorder recorder(options);
  CHECK_OK(recorder.start());
  robot_mcap::ChannelId channel = 0;
  CHECK_OK(recorder.register_channel(mock_channel(), channel));
  for (std::uint32_t index = 0; index < kDirectMessages; ++index) {
    const std::uint32_t sequence = expected_wire_sequence(index);
    auto payload = expected_payload(sequence, kDirectPayloadBytes);
    const std::uint64_t log_time = expected_log_time(index);
    const std::uint64_t publish_time = expected_publish_time(index);
    if (owned) {
      robot_mcap::OwnedMessage message;
      message.log_time_ns = log_time;
      message.publish_time_ns = publish_time;
      message.sequence = sequence;
      message.data = std::move(payload);
      CHECK_SUBMIT(recorder.submit_owned(channel, std::move(message)));
    } else {
      const robot_mcap::MessageView view{log_time, publish_time, payload.data(),
                                         payload.size(), sequence, std::nullopt};
      CHECK_SUBMIT(recorder.submit_copy(channel, view));
    }
  }
  const robot_mcap::StopResult stopped = recorder.stop();
  CHECK(stopped.ok());
  CHECK(stopped.file_state == robot_mcap::FileState::Finalized);
  const auto session = parent / "session";
  CHECK(std::filesystem::exists(session / "data_0000.mcap"));
  CHECK(std::filesystem::exists(session / "recording-config.json"));
  CHECK(std::filesystem::exists(session / "manifest.json"));
  check_manifest(session, kDirectMessages);
  const auto messages = robot_mcap_test::read_messages(session / "data_0000.mcap");
  CHECK(messages.size() == kDirectMessages);
  for (std::uint32_t sequence = 0; sequence < kDirectMessages; ++sequence) {
    check_message(messages[sequence], sequence, kDirectPayloadBytes);
  }
  return session;
}

void replay_session(const std::filesystem::path& first_session,
                    const std::filesystem::path& replay_parent) {
  const auto messages =
      robot_mcap_test::read_messages(first_session / "data_0000.mcap");
  CHECK(!messages.empty());
  std::filesystem::create_directories(replay_parent);
  robot_mcap::RecorderOptions options;
  options.parent_directory = replay_parent;
  options.session_id = "replay";
  options.queue_byte_limit = kQueueByteLimit;
  robot_mcap::Recorder recorder(options);
  CHECK_OK(recorder.start());
  const robot_mcap::ChannelSpec channel_spec{
      messages.front().topic, messages.front().encoding,
      robot_mcap::SchemaSpec{messages.front().schema_name,
                             messages.front().schema_encoding,
                             messages.front().schema_data},
      robot_mcap::PublishTimePolicy::PerMessage};
  robot_mcap::ChannelId channel = 0;
  CHECK_OK(recorder.register_channel(channel_spec, channel));
  // 本测试录制的每条消息都有 publish time，所以读回值可以直接用于重放。
  for (const auto& message : messages) {
    robot_mcap::OwnedMessage owned;
    owned.log_time_ns = message.log_time;
    owned.publish_time_ns = message.publish_time;
    owned.sequence = message.sequence;
    owned.data = message.data;
    CHECK_SUBMIT(recorder.submit_owned(channel, std::move(owned)));
  }
  const robot_mcap::StopResult stopped = recorder.stop();
  CHECK(stopped.ok());
  CHECK(stopped.file_state == robot_mcap::FileState::Finalized);
  const auto replayed =
      robot_mcap_test::read_messages(replay_parent / "replay" / "data_0000.mcap");
  check_same_stream(messages, replayed);
}

void record_with_runtime(const std::filesystem::path& root) {
  const auto parent = root / "runtime";
  std::filesystem::create_directories(parent);
  robot_mcap::RecorderOptions options;
  options.parent_directory = parent;
  options.session_id = "runtime";
  options.queue_byte_limit = kQueueByteLimit;
  auto recorder = std::make_shared<robot_mcap::Recorder>(options);
  auto sink = std::make_shared<robot_mcap::CoreRecordingSink>(recorder);
  auto flow = std::make_shared<robot_mcap::RecordingFlow>(
      robot_mcap::StartContext{parent, 0});
  robot_mcap_test::MockSourceConfig config;
  config.message_count = kRuntimeMessages;
  config.payload_size = kRuntimePayloadBytes;
  config.schema = mock_schema();
  config.publish_time_offset_ns = kPublishTimeOffsetNs;
  config.sequence_stride = kSequenceStride;
  config.sequence_offset = kSequenceOffset;
  robot_mcap::PluginRuntime runtime;
  CHECK_OK(runtime.bind_host_service<robot_mcap::IRecordingSink>(sink, "IRecordingSink"));
  CHECK_OK(runtime.add_plugin_factory("recording_flow",
                                      robot_mcap::recording_flow_factory(flow)));
  CHECK_OK(runtime.add_plugin_factory(
      config.plugin_id, [config]() -> std::shared_ptr<robot_mcap::IPlugin> {
        return std::make_shared<robot_mcap_test::MockSourcePlugin>(config);
      }));
  // 源依赖 flow 提供的 IMessageSink 和 IRecordingStatus，运行时必须先启动 flow。
  CHECK_OK(runtime.start({config.plugin_id, "recording_flow"}));
  CHECK(flow->recording());
  const robot_mcap::RuntimeStopResult stopped = runtime.stop();
  CHECK(stopped.ok());
  CHECK(flow->result().stop.has_value());
  CHECK(flow->result().stop->ok());
  const auto messages =
      robot_mcap_test::read_messages(parent / "runtime" / "data_0000.mcap");
  check_manifest(parent / "runtime", kRuntimeMessages);
  CHECK(messages.size() == kRuntimeMessages);
  for (std::uint32_t sequence = 0; sequence < kRuntimeMessages; ++sequence) {
    check_message(messages[sequence], sequence, kRuntimePayloadBytes);
  }
}

}  // namespace

int main(int argc, char** argv) {
  try {
    if (argc != 2) {
      std::cerr << "expected a test output directory\n";
      return 1;
    }
    const std::filesystem::path test_root =
        std::filesystem::path(argv[1]) / "record_replay";
    std::filesystem::remove_all(test_root);
    std::filesystem::create_directories(test_root);
    const auto copy_session = record_direct(test_root, false, "direct-copy");
    const auto owned_session = record_direct(test_root, true, "direct-owned");
    replay_session(copy_session, test_root / "replay-copy");
    replay_session(owned_session, test_root / "replay-owned");
    record_with_runtime(test_root);
    std::cout << "record_replay: ok\n";
    return 0;
  } catch (const std::exception& error) {
    std::cerr << "record_replay failed: " << error.what() << '\n';
    return 1;
  }
}
