#include "robot_mcap/plugin_runtime.hpp"
#include "robot_mcap/recorder.hpp"
#include "robot_mcap/recording_flow.hpp"

#include "support/mock_source.hpp"
#include "support/session_reader.hpp"

#include <algorithm>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <iomanip>
#include <iostream>
#include <memory>
#include <optional>
#include <sstream>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#ifndef ROBOT_MCAP_BENCH_BUILD_TYPE
#define ROBOT_MCAP_BENCH_BUILD_TYPE "unknown"
#endif

#if defined(__VERSION__)
#define ROBOT_MCAP_BENCH_COMPILER __VERSION__
#elif defined(_MSC_VER)
#define ROBOT_MCAP_BENCH_COMPILER "MSVC"
#else
#define ROBOT_MCAP_BENCH_COMPILER "unknown"
#endif

namespace {

using Clock = std::chrono::steady_clock;
using MiB = std::uint64_t;

constexpr std::uint32_t kCopyMessages = 20000;
constexpr std::uint32_t kOwnedMessages = 20000;
constexpr std::uint32_t kLargeMessages = 1000;
constexpr std::uint32_t kRuntimeMessages = 10000;
constexpr std::uint32_t kSyncMessages = 2000;
constexpr std::uint32_t kOverloadAttempts = 1000;
constexpr std::size_t kSmallPayload = 1024;
constexpr std::size_t kLargePayload = 64 * 1024;
constexpr std::size_t kOverloadPayload = 1024 * 1024;
constexpr std::uint64_t kMiB = 1024ULL * 1024ULL;
constexpr std::uint64_t kSmallQueue = 32 * kMiB;
constexpr std::uint64_t kLargeQueue = 80 * kMiB;
constexpr std::uint64_t kRuntimeQueue = 16 * kMiB;
constexpr std::uint64_t kSyncQueue = 4 * kMiB;
constexpr std::uint64_t kOverloadQueue = 1 * kMiB;
constexpr std::uint64_t kStartLogTimeNs = 1'000'000'000;
constexpr std::uint64_t kLogTimeStepNs = 1'000'000;

struct Measurement {
  std::string scenario;
  std::uint64_t payload_bytes = 0;
  std::uint64_t messages = 0;
  std::uint64_t queue_bytes = 0;
  std::uint64_t submit_ns = 0;
  std::uint64_t stop_ns = 0;
  std::uint64_t file_bytes = 0;
  std::uint64_t accepted = 0;
  std::uint64_t rejected = 0;
  std::uint64_t read_back = 0;
  bool verified = false;
  // owned 的提交阶段只做队列转移；overload 大多是拒绝。两者的吞吐数字都不能
  // 当成载荷吞吐，端到端列才是落盘吞吐。
  bool submit_throughput_meaningful = true;
  bool e2e_throughput_meaningful = true;
  std::vector<std::uint64_t> submit_latency_ns;
};

std::uint64_t elapsed_ns(Clock::time_point start, Clock::time_point end) {
  return static_cast<std::uint64_t>(
      std::chrono::duration_cast<std::chrono::nanoseconds>(end - start).count());
}

double mib_per_second(std::uint64_t bytes, std::uint64_t ns) {
  if (ns == 0) {
    return 0;
  }
  return static_cast<double>(bytes) / (1024.0 * 1024.0) /
         (static_cast<double>(ns) / 1e9);
}

std::uint64_t percentile(std::vector<std::uint64_t> values, double fraction) {
  if (values.empty()) {
    return 0;
  }
  std::sort(values.begin(), values.end());
  const auto index = static_cast<std::size_t>(fraction * (values.size() - 1));
  return values[index];
}

std::string fixed(double value) {
  std::ostringstream out;
  out << std::fixed << std::setprecision(2) << value;
  return out.str();
}

std::string microseconds_or_dash(const Measurement& measurement, double fraction) {
  if (measurement.submit_latency_ns.empty()) {
    return "-";
  }
  std::ostringstream out;
  out << std::fixed << std::setprecision(2)
      << static_cast<double>(percentile(measurement.submit_latency_ns, fraction)) / 1000.0;
  return out.str();
}

void check_ok(const robot_mcap::Status& status) {
  if (!status.ok()) {
    throw std::runtime_error(status.operation + " " + status.path.string() + ": " +
                             status.detail);
  }
}

void check_submit(const robot_mcap::SubmitResult& result) {
  if (!result.ok()) {
    throw std::runtime_error(result.status.operation + " " +
                             result.status.path.string() + ": " + result.status.detail);
  }
}

robot_mcap::SchemaSpec bench_schema() {
  return {"robot_mcap_test/MockTelemetry", "ros2msg",
          "uint32 sequence\nuint8[] payload\n"};
}

robot_mcap::ChannelSpec bench_channel() {
  return {"/bench/telemetry", "cdr", bench_schema(),
          robot_mcap::PublishTimePolicy::PerMessage};
}

std::uint64_t bench_log_time(std::uint32_t sequence) {
  return kStartLogTimeNs + static_cast<std::uint64_t>(sequence) * kLogTimeStepNs;
}

void print_environment(const std::filesystem::path& root) {
  std::cout << "# build_type=" << ROBOT_MCAP_BENCH_BUILD_TYPE
            << " compiler=" << ROBOT_MCAP_BENCH_COMPILER
            << " pointer_bits=" << sizeof(void*) * 8 << '\n';
  std::cout << "# output=" << root.string() << '\n';
}

void print_header() {
  std::cout << "scenario,payload_bytes,messages,queue_bytes,submit_ms,msgs_per_s,"
               "submit_mib_per_s,p50_us,p95_us,p99_us,stop_ms,e2e_mib_per_s,"
               "file_bytes,accepted,rejected,read_back,verified\n";
}

void print_row(const Measurement& measurement) {
  const double submit_s = static_cast<double>(measurement.submit_ns) / 1e9;
  const double messages_per_s = submit_s > 0 ? measurement.messages / submit_s : 0;
  const std::uint64_t payload_bytes = measurement.messages * measurement.payload_bytes;
  const std::uint64_t total_ns = measurement.submit_ns + measurement.stop_ns;
  const std::string messages_text =
      measurement.submit_throughput_meaningful ? fixed(messages_per_s) : "-";
  const std::string submit_mib_text =
      measurement.submit_throughput_meaningful
          ? fixed(mib_per_second(payload_bytes, measurement.submit_ns))
          : "-";
  const std::string e2e_mib_text =
      measurement.e2e_throughput_meaningful
          ? fixed(mib_per_second(payload_bytes, total_ns))
          : "-";
  std::cout << measurement.scenario << ',' << measurement.payload_bytes << ','
            << measurement.messages << ',' << measurement.queue_bytes << ','
            << fixed(static_cast<double>(measurement.submit_ns) / 1e6) << ','
            << messages_text << ',' << submit_mib_text << ','
            << microseconds_or_dash(measurement, 0.50) << ','
            << microseconds_or_dash(measurement, 0.95) << ','
            << microseconds_or_dash(measurement, 0.99) << ','
            << fixed(static_cast<double>(measurement.stop_ns) / 1e6) << ','
            << e2e_mib_text << ',' << measurement.file_bytes << ','
            << measurement.accepted << ',' << measurement.rejected << ','
            << measurement.read_back << ',' << (measurement.verified ? "true" : "false")
            << '\n';
}

Measurement record_direct(const std::filesystem::path& root, const std::string& name,
                          std::uint32_t messages, std::size_t payload_bytes,
                          std::uint64_t queue_bytes, bool owned,
                          robot_mcap::DurabilityMode durability) {
  const auto parent = root / name;
  std::filesystem::remove_all(parent);
  std::filesystem::create_directories(parent);

  robot_mcap::RecorderOptions options;
  options.parent_directory = parent;
  options.session_id = "session";
  options.queue_byte_limit = queue_bytes;
  options.durability = durability;
  robot_mcap::Recorder recorder(options);
  check_ok(recorder.start());
  robot_mcap::ChannelId channel = 0;
  check_ok(recorder.register_channel(bench_channel(), channel));

  // 载荷在计时循环外生成，submit 的数字只包含消息构造、队列和复制/转移成本。
  std::vector<std::vector<std::byte>> payloads;
  payloads.reserve(messages);
  for (std::uint32_t sequence = 0; sequence < messages; ++sequence) {
    payloads.push_back(robot_mcap_test::mock_payload(sequence, payload_bytes));
  }

  Measurement measurement;
  measurement.scenario = name;
  measurement.payload_bytes = payload_bytes;
  measurement.messages = messages;
  measurement.queue_bytes = queue_bytes;
  measurement.submit_throughput_meaningful = !owned;
  measurement.submit_latency_ns.reserve(messages);

  const auto submit_start = Clock::now();
  for (std::uint32_t sequence = 0; sequence < messages; ++sequence) {
    const auto message_start = Clock::now();
    const std::uint64_t log_time = bench_log_time(sequence);
    robot_mcap::SubmitResult submitted;
    if (owned) {
      robot_mcap::OwnedMessage message;
      message.log_time_ns = log_time;
      message.publish_time_ns = log_time;
      message.sequence = sequence;
      message.data = std::move(payloads[sequence]);
      submitted = recorder.submit_owned(channel, std::move(message));
    } else {
      const robot_mcap::MessageView view{log_time, log_time, payloads[sequence].data(),
                                         payloads[sequence].size(), sequence, std::nullopt};
      submitted = recorder.submit_copy(channel, view);
    }
    measurement.submit_latency_ns.push_back(elapsed_ns(message_start, Clock::now()));
    check_submit(submitted);
    ++measurement.accepted;
  }
  measurement.submit_ns = elapsed_ns(submit_start, Clock::now());

  const auto stop_start = Clock::now();
  const robot_mcap::StopResult stopped = recorder.stop();
  measurement.stop_ns = elapsed_ns(stop_start, Clock::now());
  if (!stopped.ok()) {
    throw std::runtime_error("stop failed: " + stopped.error.detail);
  }
  if (stopped.file_state != robot_mcap::FileState::Finalized) {
    throw std::runtime_error("session did not finalize");
  }
  if (durability == robot_mcap::DurabilityMode::Sync &&
      stopped.durability_state != robot_mcap::DurabilityState::Confirmed) {
    throw std::runtime_error("sync stop did not confirm durability");
  }

  const auto session = parent / "session";
  measurement.file_bytes = std::filesystem::file_size(session / "data_0000.mcap");
  const auto read = robot_mcap_test::read_messages(session / "data_0000.mcap");
  measurement.read_back = read.size();
  measurement.verified = read.size() == messages;
  if (!measurement.verified) {
    throw std::runtime_error("read back count mismatch for " + name);
  }
  return measurement;
}

Measurement record_runtime(const std::filesystem::path& root, const std::string& name,
                           std::uint32_t messages, std::size_t payload_bytes,
                           std::uint64_t queue_bytes) {
  const auto parent = root / name;
  std::filesystem::remove_all(parent);
  std::filesystem::create_directories(parent);

  robot_mcap::RecorderOptions options;
  options.parent_directory = parent;
  options.session_id = "runtime";
  options.queue_byte_limit = queue_bytes;
  auto recorder = std::make_shared<robot_mcap::Recorder>(options);
  auto sink = std::make_shared<robot_mcap::CoreRecordingSink>(recorder);
  auto flow =
      std::make_shared<robot_mcap::RecordingFlow>(robot_mcap::StartContext{parent, 0});

  robot_mcap_test::MockSourceConfig config;
  config.message_count = messages;
  config.payload_size = payload_bytes;
  config.schema = bench_schema();
  config.submit_owned = true;

  robot_mcap::PluginRuntime runtime;
  check_ok(runtime.bind_host_service<robot_mcap::IRecordingSink>(sink, "IRecordingSink"));
  check_ok(runtime.add_plugin_factory("recording_flow",
                                      robot_mcap::recording_flow_factory(flow)));
  check_ok(runtime.add_plugin_factory(
      config.plugin_id, [config]() -> std::shared_ptr<robot_mcap::IPlugin> {
        return std::make_shared<robot_mcap_test::MockSourcePlugin>(config);
      }));

  Measurement measurement;
  measurement.scenario = name;
  measurement.payload_bytes = payload_bytes;
  measurement.messages = messages;
  measurement.queue_bytes = queue_bytes;

  // runtime.start 包含 mock 的生成和提交循环，所以这一行是端到端装配成本。
  const auto start = Clock::now();
  check_ok(runtime.start({config.plugin_id, "recording_flow"}));
  measurement.submit_ns = elapsed_ns(start, Clock::now());
  if (!flow->recording()) {
    throw std::runtime_error("recording flow did not start");
  }

  const auto stop_start = Clock::now();
  const robot_mcap::RuntimeStopResult stopped = runtime.stop();
  measurement.stop_ns = elapsed_ns(stop_start, Clock::now());
  if (!stopped.ok()) {
    throw std::runtime_error("runtime stop failed");
  }
  if (!flow->result().stop.has_value() || !flow->result().stop->ok() ||
      flow->result().stop->file_state != robot_mcap::FileState::Finalized) {
    throw std::runtime_error("runtime flow did not finalize the session");
  }
  measurement.accepted = messages;

  const auto session = parent / "runtime";
  measurement.file_bytes = std::filesystem::file_size(session / "data_0000.mcap");
  const auto read = robot_mcap_test::read_messages(session / "data_0000.mcap");
  measurement.read_back = read.size();
  measurement.verified = read.size() == messages;
  if (!measurement.verified) {
    throw std::runtime_error("read back count mismatch for " + name);
  }
  return measurement;
}

Measurement replay_read(const std::filesystem::path& session,
                        const std::string& name, std::size_t payload_bytes,
                        std::uint64_t expected_messages) {
  const auto data_path = session / "data_0000.mcap";
  if (!std::filesystem::exists(data_path)) {
    throw std::runtime_error(name + " requires record-owned-1k; run the default suite first");
  }
  Measurement measurement;
  measurement.scenario = name;
  measurement.payload_bytes = payload_bytes;
  measurement.file_bytes = std::filesystem::file_size(data_path);
  const auto start = Clock::now();
  const auto messages = robot_mcap_test::read_messages(data_path);
  measurement.submit_ns = elapsed_ns(start, Clock::now());
  measurement.messages = messages.size();
  measurement.read_back = messages.size();
  measurement.verified =
      !messages.empty() && messages.size() == expected_messages;
  if (!measurement.verified) {
    throw std::runtime_error("replay read count mismatch for " + name);
  }
  for (std::size_t index = 0; index < messages.size(); ++index) {
    if (messages[index].sequence != index) {
      throw std::runtime_error("replay read sequence gap for " + name);
    }
  }
  if (messages.front().sequence != 0 ||
      messages.back().sequence != expected_messages - 1) {
    throw std::runtime_error("replay read sequence range mismatch for " + name);
  }
  return measurement;
}

Measurement overload(const std::filesystem::path& root, const std::string& name,
                     std::uint32_t attempts, std::size_t payload_bytes,
                     std::uint64_t queue_bytes) {
  const auto parent = root / name;
  std::filesystem::remove_all(parent);
  std::filesystem::create_directories(parent);

  robot_mcap::RecorderOptions options;
  options.parent_directory = parent;
  options.session_id = "session";
  options.queue_byte_limit = queue_bytes;
  robot_mcap::Recorder recorder(options);
  check_ok(recorder.start());
  robot_mcap::ChannelId channel = 0;
  check_ok(recorder.register_channel(bench_channel(), channel));

  const auto buffer = robot_mcap_test::mock_payload(0, payload_bytes);
  const std::uint64_t log_time = bench_log_time(0);

  Measurement measurement;
  measurement.scenario = name;
  measurement.payload_bytes = payload_bytes;
  measurement.messages = attempts;
  measurement.queue_bytes = queue_bytes;
  measurement.submit_throughput_meaningful = false;
  measurement.e2e_throughput_meaningful = false;
  measurement.submit_latency_ns.reserve(attempts);

  const auto submit_start = Clock::now();
  for (std::uint32_t attempt = 0; attempt < attempts; ++attempt) {
    const auto message_start = Clock::now();
    const robot_mcap::MessageView view{log_time, log_time, buffer.data(), buffer.size(),
                                       attempt, std::nullopt};
    const robot_mcap::SubmitResult submitted = recorder.submit_copy(channel, view);
    measurement.submit_latency_ns.push_back(elapsed_ns(message_start, Clock::now()));
    if (submitted.ok()) {
      ++measurement.accepted;
    } else {
      // overload 只接受 QueueFull。其他错误说明录制器坏了，不是过载。
      if (submitted.error != robot_mcap::SubmitError::QueueFull) {
        throw std::runtime_error("overload produced a non-QueueFull submit error");
      }
      ++measurement.rejected;
    }
  }
  measurement.submit_ns = elapsed_ns(submit_start, Clock::now());
  if (measurement.accepted == 0 || measurement.rejected == 0) {
    throw std::runtime_error("overload did not produce both accepted and rejected messages");
  }

  const auto stop_start = Clock::now();
  const robot_mcap::StopResult stopped = recorder.stop();
  measurement.stop_ns = elapsed_ns(stop_start, Clock::now());
  if (!stopped.ok()) {
    throw std::runtime_error("stop failed: " + stopped.error.detail);
  }

  const auto session = parent / "session";
  measurement.file_bytes = std::filesystem::file_size(session / "data_0000.mcap");
  const auto read = robot_mcap_test::read_messages(session / "data_0000.mcap");
  measurement.read_back = read.size();
  measurement.verified = measurement.accepted + measurement.rejected == attempts &&
                         read.size() == measurement.accepted;
  if (!measurement.verified) {
    throw std::runtime_error("overload counts do not match for " + name);
  }
  return measurement;
}

Measurement run_named(const std::filesystem::path& root, const std::string& name) {
  if (name == "record-copy-1k") {
    return record_direct(root, name, kCopyMessages, kSmallPayload, kSmallQueue, false,
                         robot_mcap::DurabilityMode::Close);
  }
  if (name == "record-owned-1k") {
    return record_direct(root, name, kOwnedMessages, kSmallPayload, kSmallQueue, true,
                         robot_mcap::DurabilityMode::Close);
  }
  if (name == "record-owned-64k") {
    return record_direct(root, name, kLargeMessages, kLargePayload, kLargeQueue, true,
                         robot_mcap::DurabilityMode::Close);
  }
  if (name == "runtime-mock-1k") {
    return record_runtime(root, name, kRuntimeMessages, kSmallPayload, kRuntimeQueue);
  }
  if (name == "replay-read-1k") {
    return replay_read(root / "record-owned-1k" / "session", name, kSmallPayload,
                       kOwnedMessages);
  }
  if (name == "sync-stop-1k") {
    return record_direct(root, name, kSyncMessages, kSmallPayload, kSyncQueue, true,
                         robot_mcap::DurabilityMode::Sync);
  }
  if (name == "overload") {
    return overload(root, name, kOverloadAttempts, kOverloadPayload, kOverloadQueue);
  }
  throw std::runtime_error("unknown scenario: " + name);
}

int run_suite(const std::filesystem::path& root) {
  const std::vector<std::string> scenarios = {
      "record-copy-1k",  "record-owned-1k", "record-owned-64k", "runtime-mock-1k",
      "replay-read-1k", "sync-stop-1k",    "overload",
  };
  for (const auto& scenario : scenarios) {
    print_row(run_named(root, scenario));
  }
  return 0;
}

}  // namespace

int main(int argc, char** argv) {
  try {
    if (argc != 2 && argc != 3) {
      std::cerr << "usage: robot_mcap_core_bench <output-dir> [scenario]\n";
      return 2;
    }
    const std::filesystem::path root = argv[1];
    std::filesystem::create_directories(root);
    print_environment(root);
    print_header();
    if (argc == 3) {
      print_row(run_named(root, argv[2]));
      return 0;
    }
    return run_suite(root);
  } catch (const std::exception& error) {
    std::cerr << "benchmark failed: " << error.what() << '\n';
    return 1;
  }
}
