#include "ros2_adapter.hpp"

#include <utility>

namespace robot_mcap::ros2 {

// ros2_adapter.hpp 的实现：QoS 到 rclcpp 的转换，以及线程安全的诊断和计数
// 容器。这些对象同时被 executor 线程和宿主收尾/测试线程访问，锁的保护范围
// 在这里固定；本文件不涉及 MCAP 或 ROS 节点。

// depth 配合 rclcpp 默认的 keep_last 历史；未设置的 deadline、lifespan、
// liveliness 等策略会以 rclcpp 默认值出现在 metadata.yaml 的 QoS 列表里。
rclcpp::QoS Ros2Qos::to_rclcpp() const {
  rclcpp::QoS qos(depth);
  if (reliable) {
    qos.reliable();
  } else {
    qos.best_effort();
  }
  if (transient_local) {
    qos.transient_local();
  }
  return qos;
}

void Ros2DiagnosticsLog::add(Ros2Diagnostic diagnostic) {
  std::lock_guard lock(mutex_);
  diagnostics_.push_back(std::move(diagnostic));
}

std::vector<Ros2Diagnostic> Ros2DiagnosticsLog::snapshot() const {
  std::lock_guard lock(mutex_);
  return diagnostics_;
}

void Ros2SourceStats::received(const std::string& topic) {
  std::lock_guard lock(mutex_);
  ++counts_[topic];
}

std::uint64_t Ros2SourceStats::count(const std::string& topic) const {
  std::lock_guard lock(mutex_);
  const auto entry = counts_.find(topic);
  return entry == counts_.end() ? 0 : entry->second;
}

}  // namespace robot_mcap::ros2
