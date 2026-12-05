// 第 4 层：接入真实 ROS 2 数据源。只在 ROBOT_MCAP_WITH_ROS2=ON 时构建。
// 装配方式与 03 相同，区别是数据源来自原生模块 robot_mcap_ros2_source，
// 宿主额外绑定配置、诊断和计数三个服务，停止后再写 metadata.yaml。

#include "ros2_adapter.hpp"

#include "robot_mcap/plugin_runtime.hpp"
#include "robot_mcap/recorder.hpp"
#include "robot_mcap/recording_flow.hpp"

#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/int32.hpp>

#include <chrono>
#include <filesystem>
#include <iostream>
#include <memory>
#include <stdexcept>
#include <string>
#include <system_error>
#include <thread>

namespace {

using namespace std::chrono_literals;
using robot_mcap::ros2::IRos2Diagnostics;
using robot_mcap::ros2::IRos2SourceConfig;
using robot_mcap::ros2::IRos2SourceStats;
using robot_mcap::ros2::Ros2DiagnosticsLog;
using robot_mcap::ros2::Ros2MetadataWriter;
using robot_mcap::ros2::Ros2Qos;
using robot_mcap::ros2::Ros2SourceOptions;
using robot_mcap::ros2::Ros2SourceStats;

// ROS 数据源插件在 apply() 里通过 IRos2SourceConfig 读取配置，所以宿主用这个
// 不可变对象提供 options() 的生命周期。
class ConfigHolder final : public IRos2SourceConfig {
 public:
  explicit ConfigHolder(Ros2SourceOptions options) : options_(std::move(options)) {}
  const Ros2SourceOptions& options() const override { return options_; }

 private:
  Ros2SourceOptions options_;
};

void check(const robot_mcap::Status& status) {
  if (!status.ok()) {
    throw std::runtime_error(status.operation + " " + status.path.string() + ": " +
                             status.detail);
  }
}

void check_stop(const robot_mcap::RuntimeStopResult& stopped) {
  if (stopped.ok()) {
    return;
  }
  std::string detail = stopped.error.operation + ": " + stopped.error.detail;
  for (const robot_mcap::Status& error : stopped.cleanup_errors) {
    detail += "; " + error.operation + ": " + error.detail;
  }
  throw std::runtime_error("runtime stop failed: " + detail);
}

// DDS 发现和订阅匹配是异步的，没有一次性事件可以等待，只能轮询。
template <typename Predicate>
bool wait_for(Predicate predicate, std::chrono::milliseconds timeout) {
  const auto deadline = std::chrono::steady_clock::now() + timeout;
  while (!predicate()) {
    if (std::chrono::steady_clock::now() >= deadline) {
      return false;
    }
    std::this_thread::sleep_for(20ms);
  }
  return true;
}

int run_example(const std::filesystem::path& root,
                const std::filesystem::path& module_path) {
  const std::filesystem::path parent = root / "04-ros2";
  std::error_code ignored;
  std::filesystem::remove_all(parent / "session", ignored);
  std::filesystem::create_directories(parent);

  // required=true：预检阶段 topic 必须已经存在，否则 flow 启动失败。
  // QoS 与发布端一致，避免订阅匹配不上。
  Ros2SourceOptions options;
  options.topics.push_back(
      {"/example/int", "std_msgs/msg/Int32", true, false, Ros2Qos{}});
  auto config = std::make_shared<ConfigHolder>(options);
  auto diagnostics = std::make_shared<Ros2DiagnosticsLog>();
  auto stats = std::make_shared<Ros2SourceStats>();

  // 装配链与 03 相同，多出的三个宿主服务供 ROS 插件使用。
  robot_mcap::RecorderOptions recorder_options;
  recorder_options.parent_directory = parent;
  recorder_options.session_id = "session";
  auto recorder = std::make_shared<robot_mcap::Recorder>(recorder_options);
  auto sink = std::make_shared<robot_mcap::CoreRecordingSink>(recorder);
  auto flow = std::make_shared<robot_mcap::RecordingFlow>(
      robot_mcap::StartContext{parent, 0});

  robot_mcap::PluginRuntime runtime;
  check(runtime.bind_host_service<robot_mcap::IRecordingSink>(sink, "IRecordingSink"));
  check(runtime.bind_host_service<IRos2SourceConfig>(config, "IRos2SourceConfig"));
  check(runtime.bind_host_service<IRos2Diagnostics>(diagnostics, "IRos2Diagnostics"));
  check(runtime.bind_host_service<IRos2SourceStats>(stats, "IRos2SourceStats"));
  check(runtime.add_plugin_factory("recording_flow",
                                   robot_mcap::recording_flow_factory(flow)));
  check(runtime.load_plugin_module(module_path));

  // 发布者必须先创建，required topic 的预检才能发现它。
  auto publisher_node = rclcpp::Node::make_shared("example_publisher");
  auto publisher = publisher_node->create_publisher<std_msgs::msg::Int32>(
      "/example/int", rclcpp::QoS(10).reliable());

  // 依赖排序保证 flow 先启动核心，再激活 ros2_source 并建立订阅。
  check(runtime.start({"ros2_source", "recording_flow"}));
  if (!wait_for([&] { return publisher->get_subscription_count() > 0; }, 5000ms)) {
    throw std::runtime_error("recording subscription did not match the publisher");
  }

  for (int value = 1; value <= 5; ++value) {
    std_msgs::msg::Int32 message;
    message.data = value;
    publisher->publish(message);
    std::this_thread::sleep_for(10ms);
  }
  // stats 在 submit_copy 成功后累加。等计数到齐再 stop，避免消息还在 DDS 队列里。
  if (!wait_for([&] { return stats->count("/example/int") == 5; }, 5000ms)) {
    throw std::runtime_error("recorder received " +
                             std::to_string(stats->count("/example/int")) +
                             " of 5 messages");
  }

  check_stop(runtime.stop());
  if (!flow->result().stop.has_value() || !flow->result().stop->ok()) {
    throw std::runtime_error("recording flow did not stop cleanly");
  }

  // 核心停止并发布清单后，适配层才能写 metadata.yaml 和改写 ros2_replay 字段。
  const std::filesystem::path session = parent / "session";
  Ros2MetadataWriter writer;
  check(writer.write(session, options, *diagnostics));

  std::cout << "recorded " << stats->count("/example/int")
            << " messages on /example/int\n";
  for (const auto& diagnostic : diagnostics->snapshot()) {
    std::cout << "diagnostic " << diagnostic.code << ": " << diagnostic.detail << '\n';
  }
  std::cout << "session: " << session.string() << '\n';
  std::cout << "metadata: " << (session / "metadata.yaml").string() << '\n';
  return 0;
}

}  // namespace

int main(int argc, char** argv) {
  const std::filesystem::path root =
      argc > 1 ? std::filesystem::path(argv[1]) : std::filesystem::path(".");
  // CMake 把构建出的模块绝对路径编进默认值；命令行第二个参数可以覆盖。
  const std::filesystem::path module_path =
      argc > 2 ? std::filesystem::path(argv[2])
               : std::filesystem::path(ROBOT_MCAP_ROS2_SOURCE_MODULE);

  rclcpp::init(0, nullptr);
  int result = 0;
  try {
    result = run_example(root, module_path);
  } catch (const std::exception& error) {
    std::cerr << "04_ros2_record failed: " << error.what() << '\n';
    result = 1;
  }
  if (rclcpp::ok()) {
    rclcpp::shutdown();
  }
  return result;
}
