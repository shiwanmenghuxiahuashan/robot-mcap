#pragma once

#include <cstdint>
#include <filesystem>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <rclcpp/qos.hpp>
#include <string>
#include <vector>

#include "robot_mcap/plugin_runtime.hpp"
#include "robot_mcap/recording_flow.hpp"
#include "robot_mcap/types.hpp"

namespace robot_mcap::ros2 {

    // ROS 2 Jazzy 适配层的公共头：QoS 映射、topic 配置、诊断/计数服务接口、
    // 消息定义加载和 metadata.yaml 收尾接口。静态库 robot_mcap_ros2_adapter
    // 与原生模块 robot_mcap_ros2_source 共用本头。
    // 关键不变量：适配层不写 MCAP，只把原始 CDR 和源时间经 IMessageSink 交给
    // 核心；ROS 依赖只存在于本插件目录，核心不链接 ROS。

    // 订阅与 metadata.yaml 共用的 QoS 配置：depth 对应 keep_last 深度，
    // reliable 对应 reliability，transient_local 对应 durability；其他策略
    // 保持 rclcpp 默认值。默认 10/reliable/volatile 与 rclcpp 订阅默认 QoS
    // 一致。同一份配置既创建订阅，也原样写入 metadata.yaml 的
    // offered_qos_profiles，改默认值会同时改变录制侧和回放侧行为。
    struct Ros2Qos {
        int  depth           = 10;
        bool reliable        = true;
        bool transient_local = false;

        rclcpp::QoS to_rclcpp() const;
    };

    // 生成 offered_qos_profiles 的 YAML 文本：单元素序列，字段与 rosbag2 自录
    // 文件一致。同一份文本写进 MCAP Channel metadata 和 metadata.yaml，
    // 只拿到 .mcap 的读取端也能恢复回放 QoS。
    std::string offered_qos_profiles_yaml(const Ros2Qos& qos);

    // 单个 topic 的录制配置。type 为 ROS 全名 pkg/msg/Type；required 缺失会让
    // 预检失败；allow_late 只对 required topic 有意义，允许它在录制开始后才
    // 出现；qos 是订阅 QoS，当前不与发布端实际 QoS 做兼容性检查。
    struct Ros2TopicOption {
        std::string topic;
        std::string type;  // pkg/msg/Type
        bool        required   = false;
        bool        allow_late = false;
        Ros2Qos     qos;
    };

    // 插件实例配置。node_name 会追加进程内自增后缀，避免同进程多实例创建
    // 重名 ROS 节点（rclcpp 默认拒绝重名）。
    struct Ros2SourceOptions {
        std::vector<Ros2TopicOption> topics;
        std::string                  node_name = "robot_mcap_ros2_source";
    };

    // 一条适配层诊断，最终并入 manifest.json 的 diagnostics[]。字段与清单契约
    // 一一对应：log_time_ns 以十进制字符串落盘，topic、log_time_ns 缺失时写
    // null；code 和 action 是下游工具匹配用的字符串标识。
    struct Ros2Diagnostic {
        std::string                  code;
        std::string                  severity = "warning";
        std::optional<std::string>   topic;
        std::optional<std::uint64_t> log_time_ns;
        std::string                  detail;
        std::string                  action;
    };

    // 宿主绑定的配置服务。插件在 apply() 取 shared_ptr 并持有到插件销毁，
    // options() 返回的引用因此一直有效。
    class IRos2SourceConfig {
       public:
        virtual ~IRos2SourceConfig()                     = default;
        virtual const Ros2SourceOptions& options() const = 0;
    };

    // 宿主绑定的诊断收集服务。add() 会从装配/预检线程和 executor 线程调用，
    // snapshot() 来自收尾或测试线程，实现必须线程安全；snapshot() 返回拷贝。
    class IRos2Diagnostics {
       public:
        virtual ~IRos2Diagnostics()                                        = default;
        virtual void                        add(Ros2Diagnostic diagnostic) = 0;
        virtual std::vector<Ros2Diagnostic> snapshot() const               = 0;
    };

    // 默认线程安全实现：mutex 保护 vector，快照复制后返回。
    class Ros2DiagnosticsLog final : public IRos2Diagnostics {
       public:
        void                        add(Ros2Diagnostic diagnostic) override;
        std::vector<Ros2Diagnostic> snapshot() const override;

       private:
        mutable std::mutex          mutex_;
        std::vector<Ros2Diagnostic> diagnostics_;
    };

    // 宿主绑定的按 topic 接收计数。数据源在 submit_copy 成功后累加，测试和
    // benchmark 用它和 MCAP 消息数对账；只统计被核心接受的提交，QueueFull、
    // Stopped、WriterFailed、InvalidArgument 的拒绝都不计入。
    class IRos2SourceStats {
       public:
        virtual ~IRos2SourceStats()                                 = default;
        virtual void          received(const std::string& topic)    = 0;
        virtual std::uint64_t count(const std::string& topic) const = 0;
    };

    // 默认线程安全实现：executor 线程写，宿主线程读。
    class Ros2SourceStats final : public IRos2SourceStats {
       public:
        void          received(const std::string& topic) override;
        std::uint64_t count(const std::string& topic) const override;

       private:
        mutable std::mutex                   mutex_;
        std::map<std::string, std::uint64_t> counts_;
    };

    // 加载结果。type 是调用方传入的原始类型名；成功时 encoding 恒为 "ros2msg"
    // （含 .idl 回退）；data 是写给外部读取方的拼接定义文本，属于落盘契约，
    // 不能随意改格式。ok() 还要求 data 非空，因此安装为 0 字节的合法定义（如
    // std_msgs/msg/Empty）会被判为不可用。
    struct SchemaText {
        std::string type;
        std::string encoding;  // 恒为 ros2msg
        std::string data;
        std::string error;

        bool ok() const noexcept {
            return error.empty() && !data.empty();
        }
    };

    // 从 ament 安装目录读取 .msg 定义并递归展开依赖，无 .msg 时回退单文件
    // .idl。常规失败（包或文件缺失、读取失败）写入返回值的 error，不抛异常；
    // 文件系统 API 自身的异常未捕获。生产路径只在 apply() 阶段调用。
    SchemaText load_message_schema(const std::string& type);

    struct Ros2MetadataOptions {
        // 测试钩子：在写 metadata.yaml 之前注入失败，同时仍发布 failed 清单。
        bool fail_for_test = false;
    };

    // 适配层收尾：宿主必须在 PluginRuntime::stop() 之后调用 write()。它读取已
    // 发布的终态清单和 MCAP，用 Jazzy rosbag2 metadata API 写 metadata.yaml，
    // 再以临时文件加重命名的方式改写 manifest.json 的 ros2_replay 与
    // diagnostics；核心不链接 ROS。失败时尽力把 ros2_replay 标成 failed。
    class Ros2MetadataWriter {
       public:
        explicit Ros2MetadataWriter(Ros2MetadataOptions options = {});

        // 前置条件：session_directory 是已停止并发布终态清单的会话目录。
        // 非线程安全；一次会话只应调用一次，重试会再次追加诊断。
        Status write(
            const std::filesystem::path& session_directory,
            const Ros2SourceOptions&     source_options,
            const IRos2Diagnostics&      diagnostics
        ) const;

       private:
        Ros2MetadataOptions options_;
    };

}  // namespace robot_mcap::ros2
