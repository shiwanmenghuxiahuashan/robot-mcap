#include "ros2_adapter.hpp"

#ifdef ROBOT_MCAP_ROS2_HUMBLE
#include <rosbag2_transport/qos.hpp>
#else
#include <rosbag2_storage/qos.hpp>
#endif

#include <utility>

namespace robot_mcap::ros2 {

    /// @file
    /// @brief ros2_adapter.hpp 的实现：QoS 到 rclcpp 的转换，以及线程安全的诊断和计数容器。
    /// @details 这些对象同时被 executor 线程和宿主收尾/测试线程访问，锁的保护范围在这里固定；
    ///          本文件不涉及 MCAP 或 ROS 节点。

    /// @brief 转换为 rclcpp 的 QoS 对象。
    /// @details depth 配合 rclcpp 默认的 keep_last 历史；未设置的 deadline、lifespan、liveliness
    ///          等策略会以 rclcpp 默认值出现在 metadata.yaml 的 QoS 列表里。
    /// @return rclcpp::QoS。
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

    /// @brief 生成 offered_qos_profiles 的 YAML 文本。
    /// @details 用本发行版自带的序列化器，保证和 rosbag2 自己写 MCAP 时的格式一致：Humble 走
    ///          rosbag2_transport 的 YAML 编码（整数策略），Jazzy 走 rosbag2_storage 的 version 9
    ///          格式（字符串策略）。读取端两种都接受，同发行版写出/读回则完全对称。
    std::string offered_qos_profiles_yaml(const Ros2Qos& qos) {
#ifdef ROBOT_MCAP_ROS2_HUMBLE
        YAML::Node profiles(YAML::NodeType::Sequence);
        profiles.push_back(rosbag2_transport::Rosbag2QoS(qos.to_rclcpp()));
        return YAML::Dump(profiles);
#else
        return rosbag2_storage::serialize_rclcpp_qos_vector({qos.to_rclcpp()}, 9);
#endif
    }

    /// @brief 追加一条诊断。
    void Ros2DiagnosticsLog::add(Ros2Diagnostic diagnostic) {
        std::lock_guard lock(mutex_);
        diagnostics_.push_back(std::move(diagnostic));
    }

    /// @brief 返回诊断快照拷贝。
    std::vector<Ros2Diagnostic> Ros2DiagnosticsLog::snapshot() const {
        std::lock_guard lock(mutex_);
        return diagnostics_;
    }

    /// @brief 记录一条被接受的提交。
    void Ros2SourceStats::received(const std::string& topic) {
        std::lock_guard lock(mutex_);
        ++counts_[topic];
    }

    /// @brief 查询某个 topic 的计数。
    std::uint64_t Ros2SourceStats::count(const std::string& topic) const {
        std::lock_guard lock(mutex_);
        const auto      entry = counts_.find(topic);
        return entry == counts_.end() ? 0 : entry->second;
    }

}  // namespace robot_mcap::ros2
