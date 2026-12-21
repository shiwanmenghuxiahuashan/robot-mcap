/// @file
/// @brief Jazzy 环境下的真实 ROS 2 往返测试，由 CTest 目标 ros2_record_replay 调用。
/// @details 用真实发布/订阅把 std_msgs 消息录进 MCAP，写出 metadata.yaml，再用
///          ros2 bag info/play 和独立订阅端核对 topic、QoS 兼容性和消息集合。
///          与核心 mock 测试分工：record_replay 锁定不依赖 ROS 的录制契约；这里只证明
///          ROS 适配层、Jazzy 元数据 API 和 rosbag2 工具能互操作，两边不能互相替代。
///          运行前必须 source /opt/ros/jazzy/setup.bash（CTest 命令已处理）。

#include <algorithm>
#include <chrono>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <functional>
#include <iostream>
#include <mcap/reader.hpp>
#include <memory>
#include <mutex>
#include <nlohmann/json.hpp>
#include <rclcpp/executors/single_threaded_executor.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/int32.hpp>
#include <std_msgs/msg/int64.hpp>
#include <stdexcept>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include "robot_mcap/plugin_runtime.hpp"
#include "robot_mcap/recorder.hpp"
#include "robot_mcap/recording_flow.hpp"
#include "ros2_adapter.hpp"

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
    using robot_mcap::ros2::Ros2TopicOption;

/// @details 失败抛 runtime_error，main 捕获后 shutdown 并返回 1；CHECK_OK 附带 Status
///          的 operation、path 和 detail。
#define CHECK(condition)                                                 \
    do {                                                                 \
        if (!(condition)) {                                              \
            throw std::runtime_error(                                    \
                std::string(__FILE__) + ":" + std::to_string(__LINE__) + \
                ": check failed: " #condition                            \
            );                                                           \
        }                                                                \
    } while (false)

    void check_ok(const robot_mcap::Status& status) {
        if (!status.ok()) {
            throw std::runtime_error(
                status.operation + " " + status.path.string() + ": " + status.detail
            );
        }
    }

/// @brief 断言 Status 成功。
#define CHECK_OK(expression) check_ok(expression)

    std::string read_file(const std::filesystem::path& path) {
        std::ifstream input(path, std::ios::binary);
        if (!input) {
            throw std::runtime_error("cannot open " + path.string());
        }
        return std::string(
            (std::istreambuf_iterator<char>(input)),
            std::istreambuf_iterator<char>()
        );
    }

    /// @brief 先递归删除再创建，保证用例从空会话目录开始；删除错误被忽略，因为测试关心
    /// @details 的是新会话内容，上一次失败留下的残留不应阻止本次运行。
    void reset_directory(const std::filesystem::path& path) {
        std::error_code ignored;
        std::filesystem::remove_all(path, ignored);
        std::filesystem::create_directories(path);
    }

    /// @details 轮询等待跨线程或跨进程条件（DDS 发现、ros2 bag play 子进程），所以用 20 ms
    ///          轮询而不是条件变量；超时返回 false，由调用点断言。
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

    /// @brief 运行外部 ros2 命令并合并 stderr。返回值是 pclose 的等待状态，0 表示命令正常
    /// @details 退出；输出保留下来用于断言 ros2 bag info 的字段。
    std::pair<int, std::string> run_capture(const std::string& command) {
        std::string output;
        std::FILE*  pipe = popen((command + " 2>&1").c_str(), "r");
        if (pipe == nullptr) {
            return {-1, "popen failed"};
        }
        char buffer[4096];
        while (std::fgets(buffer, sizeof(buffer), pipe) != nullptr) {
            output += buffer;
        }
        const int status = pclose(pipe);
        return {status, output};
    }

    /// @details 把 Ros2SourceOptions 以 IRos2SourceConfig 暴露给插件。holder 持有自己的副本；
    ///          Fixture 通过 shared_ptr 把它绑定为宿主服务，插件在录制期间看到的是这份不可变
    ///          配置，测试线程也一直持有同一个对象。
    class ConfigHolder final : public IRos2SourceConfig {
       public:
        explicit ConfigHolder(Ros2SourceOptions options) : options_(std::move(options)) {
        }
        const Ros2SourceOptions& options() const override {
            return options_;
        }

       private:
        Ros2SourceOptions options_;
    };

    /// @details 按宿主方式装配一次 ROS 录制：Recorder -> CoreRecordingSink -> RecordingFlow，
    ///          再绑定配置、诊断和统计服务，最后加载 ROS source 原生模块。
    ///          成员声明顺序保证 runtime_ 先于宿主服务销毁：模块在服务对象还活着时卸载，
    ///          不会留下指向已销毁服务的回调。
    class Fixture {
       public:
        Fixture(
            const std::filesystem::path& parent,
            std::string                  session_id,
            Ros2SourceOptions            options,
            const std::filesystem::path& module_path
        )
            : parent_(parent),
              session_id_(std::move(session_id)),
              options_(std::move(options)),
              module_path_(module_path),
              config_(std::make_shared<ConfigHolder>(options_)),
              diagnostics_(std::make_shared<Ros2DiagnosticsLog>()),
              stats_(std::make_shared<Ros2SourceStats>()) {
            robot_mcap::RecorderOptions recorder_options;
            recorder_options.parent_directory = parent_;
            recorder_options.session_id       = session_id_;
            recorder_ = std::make_shared<robot_mcap::Recorder>(recorder_options);
            sink_     = std::make_shared<robot_mcap::CoreRecordingSink>(recorder_);
            /// @note required_free_bytes = 0：磁盘空间预检不在本测试范围。
            flow_ =
                std::make_shared<robot_mcap::RecordingFlow>(robot_mcap::StartContext{parent_, 0});
            runtime_ = std::make_unique<robot_mcap::PluginRuntime>();
            /// @note 宿主服务和插件工厂必须在 start 之前注册，runtime 在 start 时统一校验依赖。
            check_ok(
                runtime_->bind_host_service<robot_mcap::IRecordingSink>(sink_, "IRecordingSink")
            );
            check_ok(runtime_->bind_host_service<IRos2SourceConfig>(config_, "IRos2SourceConfig"));
            check_ok(
                runtime_->bind_host_service<IRos2Diagnostics>(diagnostics_, "IRos2Diagnostics")
            );
            check_ok(runtime_->bind_host_service<IRos2SourceStats>(stats_, "IRos2SourceStats"));
            check_ok(runtime_->add_plugin_factory(
                "recording_flow",
                robot_mcap::recording_flow_factory(flow_)
            ));
            check_ok(runtime_->load_plugin_module(module_path_));
        }

        robot_mcap::Status start() {
            /// @details 参数顺序与依赖方向相反：flow 先 apply 提供 IMessageSink/IRecordingStatus、
            ///          先 activate 让核心开始录制，之后 ros2_source 的 activate
            ///          才能注册通道和订阅。
            return runtime_->start({"ros2_source", "recording_flow"});
        }

        robot_mcap::RuntimeStopResult stop() {
            return runtime_->stop();
        }

        const Ros2SourceOptions& options() const {
            return options_;
        }
        const std::shared_ptr<Ros2DiagnosticsLog>& diagnostics() const {
            return diagnostics_;
        }
        const std::shared_ptr<Ros2SourceStats>& stats() const {
            return stats_;
        }
        const std::shared_ptr<robot_mcap::RecordingFlow>& flow() const {
            return flow_;
        }
        std::filesystem::path session_directory() const {
            return parent_ / session_id_;
        }

       private:
        std::filesystem::path                          parent_;
        std::string                                    session_id_;
        Ros2SourceOptions                              options_;
        std::filesystem::path                          module_path_;
        std::shared_ptr<robot_mcap::Recorder>          recorder_;
        std::shared_ptr<robot_mcap::CoreRecordingSink> sink_;
        std::shared_ptr<robot_mcap::RecordingFlow>     flow_;
        std::shared_ptr<ConfigHolder>                  config_;
        std::shared_ptr<Ros2DiagnosticsLog>            diagnostics_;
        std::shared_ptr<Ros2SourceStats>               stats_;
        std::unique_ptr<robot_mcap::PluginRuntime>     runtime_;
    };

    /// @brief 用上游 reader 数物理 Message 数；打不开或迭代出错都返回 0，调用点用精确数量
    /// @details 断言，所以 0 不会被误当成合法结果。
    std::size_t count_messages(const std::filesystem::path& path) {
        mcap::McapReader reader;
        if (!reader.open(path.string()).ok()) {
            return 0;
        }
        std::size_t count = 0;
        auto        view  = reader.readMessages();
        for (auto iterator = view.begin(); iterator != view.end(); ++iterator) {
            ++count;
        }
        if (!view.status().ok()) {
            return 0;
        }
        reader.close();
        return count;
    }

    /// @brief 锁定 ament 索引查找和递归展开：Twist 必须展开出 Vector3 和 float64 x，
    /// @details 缺失类型返回失败而不是空 schema。这条不启动 ROS 图，是最便宜的适配层检查。
    void test_schema_expansion() {
        const auto schema = robot_mcap::ros2::load_message_schema("geometry_msgs/msg/Twist");
        CHECK(schema.ok());
        CHECK(schema.encoding == "ros2msg");
        CHECK(schema.data.find("Vector3") != std::string::npos);
        CHECK(schema.data.find("float64 x") != std::string::npos);
        const auto missing =
            robot_mcap::ros2::load_message_schema("no_such_package/msg/NoSuchType");
        CHECK(!missing.ok());
    }

    /// @brief 必需 topic 不存在且不允许迟到时，预检必须让 flow 启动失败：runtime.start
    /// @details 返回错误、flow 记录 Failed、没有 stop 结果、会话目录根本不会创建。
    ///          最后 runtime.stop() 必须也失败，因为失败的 runtime 是一次性的，stop 返回
    ///          缓存的失败而不是假装正常收尾。失败意味着预检失败仍会留下半成品会话。
    void test_missing_required_topic(
        const std::filesystem::path& root,
        const std::filesystem::path& module_path
    ) {
        const auto directory = root / "missing";
        reset_directory(directory);
        Ros2SourceOptions options;
        Ros2TopicOption   topic;
        topic.topic    = "/test/missing";
        topic.type     = "std_msgs/msg/Int32";
        topic.required = true;
        options.topics.push_back(topic);
        Fixture    fixture(directory, "missing-session", options, module_path);
        const auto status = fixture.start();
        CHECK(!status.ok());
        CHECK(status.detail.find("required topic is missing") != std::string::npos);
        CHECK(fixture.flow()->result().start == robot_mcap::FlowStartState::Failed);
        CHECK(!fixture.flow()->result().stop.has_value());
        CHECK(!std::filesystem::exists(fixture.session_directory()));
        CHECK(!fixture.stop().ok());
    }

    /// @brief 录两条真实消息并正常停止核心，然后用测试钩子让 metadata 写入在写文件前失败。
    /// @details 锁定 v1 契约的隔离边界：核心已正常停止（MCAP 已完成、含 2 条消息），适配层的
    ///          后置失败只改 manifest 的 ros2_replay：state 为 failed、metadata_path 为 null，
    ///          产生 ros2_metadata_error 诊断，磁盘上没有 metadata.yaml；核心数据不能因为
    ///          适配层失败而丢失。
    ///          发布前等待订阅匹配是必要的：ROS 默认不保留历史消息，发现前的发布直接丢失。
    void test_metadata_failure(
        const std::filesystem::path& root,
        const std::filesystem::path& module_path
    ) {
        const auto directory = root / "metadata-failure";
        reset_directory(directory);
        Ros2SourceOptions options;
        options.topics.push_back({"/test/int", "std_msgs/msg/Int32", true, false, Ros2Qos{}});

        auto publisher_node = rclcpp::Node::make_shared("metadata_failure_publisher");
        auto publisher      = publisher_node->create_publisher<std_msgs::msg::Int32>(
            "/test/int",
            rclcpp::QoS(10).reliable()
        );

        Fixture fixture(directory, "metadata-failure-session", options, module_path);
        CHECK_OK(fixture.start());
        CHECK(wait_for([&] { return publisher->get_subscription_count() > 0; }, 5000ms));
        for (int value = 1; value <= 2; ++value) {
            std_msgs::msg::Int32 message;
            message.data = value;
            publisher->publish(message);
        }
        CHECK(wait_for([&] { return fixture.stats()->count("/test/int") == 2; }, 5000ms));
        const auto stopped = fixture.stop();
        CHECK(stopped.ok());

        Ros2MetadataWriter writer({true});
        const auto         failed =
            writer.write(fixture.session_directory(), options, *fixture.diagnostics());
        CHECK(!failed.ok());
        CHECK(failed.detail.find("injected") != std::string::npos);

        const auto manifest =
            nlohmann::json::parse(read_file(fixture.session_directory() / "manifest.json"));
        CHECK(manifest["ros2_replay"]["state"] == "failed");
        CHECK(manifest["ros2_replay"]["metadata_path"].is_null());
        bool found_metadata_error = false;
        for (const auto& diagnostic : manifest["diagnostics"]) {
            if (diagnostic["code"] == "ros2_metadata_error") {
                found_metadata_error = true;
            }
        }
        CHECK(found_metadata_error);
        CHECK(!std::filesystem::exists(fixture.session_directory() / "metadata.yaml"));
        CHECK(count_messages(fixture.session_directory() / "data_0000.mcap") == 2);
    }

    /// @brief 覆盖四个配置 topic，共 10 条消息：
    /// @details   /test/int          启动时存在，required，reliable，录 5 条
    ///            /test/late         启动后出现，required + allow_late，录 3 条，须有 late 诊断
    ///            /test/conflict     类型不匹配（配置 Int32，发布 Int64），optional，跳过不录
    ///            /test/best_effort  best-effort QoS，录 2 条，验证 QoS 映射
    ///          另有 /test/unselected 未配置，发布的 1 条必须完全不出现。
    ///          停止后用 Ros2MetadataWriter 写 metadata.yaml，再依次验证 manifest、ros2 bag
    ///          info、ros2 bag play 和独立订阅端；把“我们写的文件”交给官方工具读取，能发现
    ///          只有自家 reader 才能接受的私有格式。
    void test_record_and_replay(
        const std::filesystem::path& root,
        const std::filesystem::path& module_path
    ) {
        const auto directory = root / "record-replay";
        reset_directory(directory);
        Ros2SourceOptions options;
        options.topics = {
            {"/test/int", "std_msgs/msg/Int32", true, false, Ros2Qos{}},
            {"/test/late", "std_msgs/msg/Int32", true, true, Ros2Qos{}},
            {"/test/conflict", "std_msgs/msg/Int32", false, true, Ros2Qos{}},
            {"/test/best_effort", "std_msgs/msg/Int32", true, false, Ros2Qos{5, false, false}},
        };

        auto publisher_node = rclcpp::Node::make_shared("record_replay_publisher");
        auto int_publisher  = publisher_node->create_publisher<std_msgs::msg::Int32>(
            "/test/int",
            rclcpp::QoS(10).reliable()
        );
        auto best_effort_publisher = publisher_node->create_publisher<std_msgs::msg::Int32>(
            "/test/best_effort",
            rclcpp::QoS(5).best_effort()
        );
        auto unselected_publisher = publisher_node->create_publisher<std_msgs::msg::Int32>(
            "/test/unselected",
            rclcpp::QoS(10).reliable()
        );

        Fixture fixture(directory, "record-replay-session", options, module_path);
        CHECK_OK(fixture.start());
        /// @details 等录制端的订阅匹配后再发布：普通 publisher 不保留历史消息，发现前发出的
        ///          消息会直接丢失，统计数就不可重复。
        CHECK(wait_for([&] { return int_publisher->get_subscription_count() > 0; }, 5000ms));
        CHECK(
            wait_for([&] { return best_effort_publisher->get_subscription_count() > 0; }, 5000ms)
        );

        /// @note late topic 的发布者在录制开始后才创建，用真实发现过程触发迟到诊断。
        auto late_publisher = publisher_node->create_publisher<std_msgs::msg::Int32>(
            "/test/late",
            rclcpp::QoS(10).reliable()
        );
        CHECK(wait_for([&] { return late_publisher->get_subscription_count() > 0; }, 5000ms));

        /// @note 发布 Int64 制造类型冲突；可选 topic 应跳过并记诊断，不能订阅错误类型。
        auto conflict_publisher = publisher_node->create_publisher<std_msgs::msg::Int64>(
            "/test/conflict",
            rclcpp::QoS(10).reliable()
        );
        CHECK(wait_for(
            [&] {
                for (const auto& diagnostic : fixture.diagnostics()->snapshot()) {
                    if (diagnostic.code == "ros2_topic_type_conflict" &&
                        diagnostic.topic.value_or("") == "/test/conflict") {
                        return true;
                    }
                }
                return false;
            },
            5000ms
        ));
        /// @note 类型冲突的 topic 不应被订阅，所以发布者看到的订阅数为 0。
        CHECK(conflict_publisher->get_subscription_count() == 0);

        for (int value = 1; value <= 5; ++value) {
            std_msgs::msg::Int32 message;
            message.data = value;
            int_publisher->publish(message);
            std::this_thread::sleep_for(10ms);
        }
        for (int value = 11; value <= 13; ++value) {
            std_msgs::msg::Int32 message;
            message.data = value;
            late_publisher->publish(message);
            std::this_thread::sleep_for(10ms);
        }
        for (int value = 21; value <= 22; ++value) {
            std_msgs::msg::Int32 message;
            message.data = value;
            best_effort_publisher->publish(message);
            std::this_thread::sleep_for(10ms);
        }
        /// @note 未配置的 topic 也真实发布一条，证明录制端只订阅配置中的 topic。
        {
            std_msgs::msg::Int32 message;
            message.data = 99;
            unselected_publisher->publish(message);
        }
        /// @details stats 在 submit 成功后递增；计数到齐说明源端已收到并提交全部消息，但不保证
        ///          写线程已落盘，落盘保证要等 stop()。
        CHECK(wait_for(
            [&] {
                return fixture.stats()->count("/test/int") == 5 &&
                       fixture.stats()->count("/test/late") == 3 &&
                       fixture.stats()->count("/test/best_effort") == 2;
            },
            5000ms
        ));
        CHECK(fixture.stats()->count("/test/unselected") == 0);

        const auto stopped = fixture.stop();
        CHECK(stopped.ok());
        /// @details flow 的 stop 结果必须存在且 ok，且核心文件终态完成，说明关闭顺序走完了
        ///          stop -> wait -> finalize。
        CHECK(fixture.flow()->result().stop.has_value());
        CHECK(fixture.flow()->result().stop->ok());
        CHECK(fixture.flow()->result().stop->file_state == robot_mcap::FileState::Finalized);
        /// @note 三个已订阅 topic 的 5 + 3 + 2 条；conflict 和 unselected 不计入。
        CHECK(count_messages(fixture.session_directory() / "data_0000.mcap") == 10);

        Ros2MetadataWriter writer;
        CHECK_OK(writer.write(fixture.session_directory(), options, *fixture.diagnostics()));
        /// @details metadata.yaml 是 rosbag2 的入口，字段必须与 MCAP 和配置一致；未配置的 topic
        ///          不能出现在元数据里。
        const auto metadata_path = fixture.session_directory() / "metadata.yaml";
        CHECK(std::filesystem::exists(metadata_path));
        const auto metadata = read_file(metadata_path);
        CHECK(metadata.find("storage_identifier: mcap") != std::string::npos);
        CHECK(metadata.find("message_count: 10") != std::string::npos);
        CHECK(metadata.find("/test/int") != std::string::npos);
        CHECK(metadata.find("/test/late") != std::string::npos);
        CHECK(metadata.find("/test/best_effort") != std::string::npos);
        CHECK(metadata.find("std_msgs/msg/Int32") != std::string::npos);
#ifdef ROBOT_MCAP_ROS2_HUMBLE
        CHECK(metadata.find("reliability: 2") != std::string::npos);
#else
        CHECK(metadata.find("reliability: best_effort") != std::string::npos);
#endif
        CHECK(metadata.find("/test/unselected") == std::string::npos);

        const auto manifest =
            nlohmann::json::parse(read_file(fixture.session_directory() / "manifest.json"));
        /// @note ready 表示适配产物齐备；channels 只包含实际成功注册的三个通道。
        CHECK(manifest["state"] == "finalized");
        CHECK(manifest["ros2_replay"]["state"] == "ready");
        CHECK(manifest["ros2_replay"]["metadata_path"] == "metadata.yaml");
        CHECK(manifest["channels"].size() == 3);
        bool unselected_channel = false;
        for (const auto& channel : manifest["channels"]) {
            if (channel["topic"] == "/test/unselected") {
                unselected_channel = true;
            }
        }
        CHECK(!unselected_channel);
        /// @details late_allowed 在启动预检产生，late 在发现时产生；两个都出现才证明允许迟到
        ///          和迟到上报都生效。queue_full 必须没有，出现即说明有消息被拒，数量和回放
        ///          断言都不可信。
        bool late_allowed  = false;
        bool late_seen     = false;
        bool conflict_seen = false;
        bool queue_full    = false;
        for (const auto& diagnostic : manifest["diagnostics"]) {
            const auto code = diagnostic["code"].get<std::string>();
            late_allowed    = late_allowed || code == "ros2_topic_late_allowed";
            late_seen       = late_seen || code == "ros2_topic_late";
            conflict_seen   = conflict_seen || code == "ros2_topic_type_conflict";
            queue_full      = queue_full || code == "ros2_queue_full";
        }
        CHECK(late_allowed);
        CHECK(late_seen);
        CHECK(conflict_seen);
        CHECK(!queue_full);

        /// @note 官方工具必须能识别 storage、topic、类型和每个 topic 的计数。
        const auto info =
            run_capture("ros2 bag info \"" + fixture.session_directory().string() + "\"");
        CHECK(info.first == 0);
        CHECK(info.second.find("Messages:") != std::string::npos);
        CHECK(info.second.find("Count: 5") != std::string::npos);
        CHECK(info.second.find("Count: 3") != std::string::npos);
        CHECK(info.second.find("Count: 2") != std::string::npos);
        CHECK(info.second.find("/test/int") != std::string::npos);
        CHECK(info.second.find("/test/late") != std::string::npos);
        CHECK(info.second.find("/test/best_effort") != std::string::npos);
        CHECK(info.second.find("std_msgs/msg/Int32") != std::string::npos);
        CHECK(info.second.find("/test/unselected") == std::string::npos);

        /// @note 独立订阅端走 rosbag2 play 的公开路径，不经过本项目的 reader。
        std::mutex                values_mutex;
        std::vector<std::int32_t> int_values;
        std::vector<std::int32_t> late_values;
        std::vector<std::int32_t> best_effort_values;
        auto subscriber_node  = rclcpp::Node::make_shared("record_replay_subscriber");
        auto int_subscription = subscriber_node->create_subscription<std_msgs::msg::Int32>(
            "/test/int",
            rclcpp::QoS(10).reliable(),
            [&](const std_msgs::msg::Int32::SharedPtr message) {
                std::lock_guard lock(values_mutex);
                int_values.push_back(message->data);
            }
        );
        auto late_subscription = subscriber_node->create_subscription<std_msgs::msg::Int32>(
            "/test/late",
            rclcpp::QoS(10).reliable(),
            [&](const std_msgs::msg::Int32::SharedPtr message) {
                std::lock_guard lock(values_mutex);
                late_values.push_back(message->data);
            }
        );
        auto best_effort_subscription = subscriber_node->create_subscription<std_msgs::msg::Int32>(
            "/test/best_effort",
            rclcpp::QoS(5).best_effort(),
            [&](const std_msgs::msg::Int32::SharedPtr message) {
                std::lock_guard lock(values_mutex);
                best_effort_values.push_back(message->data);
            }
        );
        auto executor = std::make_shared<rclcpp::executors::SingleThreadedExecutor>();
        executor->add_node(subscriber_node);
        std::thread spin_thread([&] {
            try {
                executor->spin();
            } catch (...) {
            }
        });

        /// @details 子进程回放；--delay 1.0 给外部订阅端和 DDS 发现留时间。exit code 0 只说明
        ///          play 正常结束，消息是否到达由下面的订阅端计数和值集合确认。
        const auto play = run_capture(
            "ros2 bag play --delay 1.0 \"" + fixture.session_directory().string() + "\""
        );
        CHECK(play.first == 0);
        const bool received = wait_for(
            [&] {
                std::lock_guard lock(values_mutex);
                return int_values.size() == 5 && late_values.size() == 3 &&
                       best_effort_values.size() == 2;
            },
            5000ms
        );
        executor->cancel();
        spin_thread.join();
        CHECK(received);
        {
            std::lock_guard lock(values_mutex);
            /// @details 只比较消息值集合，不锁定回放顺序：跨 topic 的调度和 DDS 交付时序不在
            ///          本测试的契约内。
            std::sort(int_values.begin(), int_values.end());
            std::sort(late_values.begin(), late_values.end());
            std::sort(best_effort_values.begin(), best_effort_values.end());
            CHECK(int_values == std::vector<std::int32_t>({1, 2, 3, 4, 5}));
            CHECK(late_values == std::vector<std::int32_t>({11, 12, 13}));
            CHECK(best_effort_values == std::vector<std::int32_t>({21, 22}));
        }
    }

}  // namespace

/// @brief 测试入口。
/// @param argc 参数个数。
/// @param argv 参数数组。
/// @return 成功返回 0，失败返回 1。
int main(int argc, char** argv) {
    try {
        if (argc != 3) {
            std::cerr << "expected plugin module path and test output directory\n";
            return 1;
        }
        /// @details 参数：argv[1] 是 ROS source 原生模块路径，argv[2] 是测试输出根目录。
        ///          init 必须早于任何节点创建；四个用例共用同一个进程和 ROS 上下文。
        rclcpp::init(0, nullptr);
        const std::filesystem::path module_path = argv[1];
        const auto                  root        = std::filesystem::path(argv[2]);
        reset_directory(root);

        test_schema_expansion();
        test_missing_required_topic(root, module_path);
        test_metadata_failure(root, module_path);
        test_record_and_replay(root, module_path);

        rclcpp::shutdown();
    } catch (const std::exception& exception) {
        std::cerr << exception.what() << '\n';
        if (rclcpp::ok()) {
            rclcpp::shutdown();
        }
        return 1;
    }
    return 0;
}
