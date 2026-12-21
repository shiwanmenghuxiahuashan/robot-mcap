/// @file
/// @brief ROS 2 对比 benchmark。
/// @details 合成发布端（publish / publish-realistic）和自研 ros2_source 录制端（record-ours /
///          record-ours-realistic）。由 benchmarks/ros2_compare.sh 配对调用，输出行被脚本按前缀
///          解析，改格式要同步脚本。
///          发布端等订阅者就绪后才计时；录制端固定窗口后主动 stop，窗口由脚本保证覆盖发布端
///          的最长发现等待加负载时长。单次运行只做功能检查，README 的基线按每档 5 次取中位数。
#include <algorithm>
#include <chrono>
#include <cstdint>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <functional>
#include <iostream>
#include <map>
#include <mcap/reader.hpp>
#include <memory>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp/serialization.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/msg/point_field.hpp>
#include <std_msgs/msg/u_int8_multi_array.hpp>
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

    constexpr const char* kTopicType = "std_msgs/msg/UInt8MultiArray";

    /// @details 实际机器人画像的默认参数。相机和雷达用消息数据区大小，关节和底盘用近似值。
    ///          改这里即可调整 topic、几何、关节数、速率和 QoS。
    struct RealisticTopic {
        std::string   topic;
        std::string   type;
        double        rate_hz;
        std::size_t   payload_bytes;
        std::uint32_t width       = 0;
        std::uint32_t height      = 0;
        std::uint32_t point_count = 0;
        std::uint32_t joint_count = 0;
        bool          reliable    = true;
    };

    /// @details payload 口径：相机 width*height*3（rgb8 数据区），雷达 points*16，关节
    ///          64 + 24*joints，里程计固定 768。它们是构造消息用的名义字节数，不是 CDR 序列化后
    ///          的精确长度；README 的 payload MiB/s 按名义值算，MCAP 文件会更大。
    RealisticTopic
    camera_topic(std::string topic, double rate_hz, std::uint32_t width, std::uint32_t height) {
        RealisticTopic spec;
        spec.topic         = std::move(topic);
        spec.type          = "sensor_msgs/msg/Image";
        spec.rate_hz       = rate_hz;
        spec.width         = width;
        spec.height        = height;
        spec.payload_bytes = static_cast<std::size_t>(width) * height * 3;
        spec.reliable      = true;
        return spec;
    }

    RealisticTopic joint_topic(std::string topic, double rate_hz, std::uint32_t joints) {
        RealisticTopic spec;
        spec.topic         = std::move(topic);
        spec.type          = "sensor_msgs/msg/JointState";
        spec.rate_hz       = rate_hz;
        spec.joint_count   = joints;
        spec.payload_bytes = 64 + static_cast<std::size_t>(joints) * 24;
        spec.reliable      = true;
        return spec;
    }

    RealisticTopic odom_topic(std::string topic, double rate_hz) {
        RealisticTopic spec;
        spec.topic         = std::move(topic);
        spec.type          = "nav_msgs/msg/Odometry";
        spec.rate_hz       = rate_hz;
        spec.payload_bytes = 768;
        spec.reliable      = true;
        return spec;
    }

    RealisticTopic lidar_topic(std::string topic, double rate_hz, std::uint32_t points) {
        RealisticTopic spec;
        spec.topic         = std::move(topic);
        spec.type          = "sensor_msgs/msg/PointCloud2";
        spec.rate_hz       = rate_hz;
        spec.point_count   = points;
        spec.payload_bytes = static_cast<std::size_t>(points) * 16;
        spec.reliable      = true;
        return spec;
    }

    /// @details 默认 QoS 是 reliable depth 10，为了和 rosbag2 的默认录制配置对齐，作为对照；
    ///          真实相机和雷达常用 best_effort。README 的 best-effort 试跑在 9p 输出上实测到
    ///          自研只录到 3 帧相机、0 帧雷达，说明这套默认值不是真实传感器配置。
    const std::vector<RealisticTopic>& realistic_topics() {
        static const std::vector<RealisticTopic> topics = {
            camera_topic("/camera/front_left", 30.0, 640, 480),
            camera_topic("/camera/front_right", 30.0, 640, 480),
            camera_topic("/camera/left", 30.0, 640, 480),
            camera_topic("/camera/right", 30.0, 640, 480),
            camera_topic("/camera/rear", 30.0, 640, 480),
            joint_topic("/arm/left/joint_states", 100.0, 7),
            joint_topic("/arm/right/joint_states", 100.0, 7),
            odom_topic("/chassis/odom", 50.0),
            lidar_topic("/lidar/front", 10.0, 100000),
            lidar_topic("/lidar/rear", 10.0, 100000),
        };
        return topics;
    }

    void check_ok(const robot_mcap::Status& status) {
        if (!status.ok()) {
            throw std::runtime_error(
                status.operation + " " + status.path.string() + ": " + status.detail
            );
        }
    }

    /// @details session_bytes 统计整个会话目录，含 MCAP、配置、清单和 metadata.yaml；
    ///          和单个 data_0000.mcap 的 file_bytes 不是同一口径。
    std::uint64_t directory_bytes(const std::filesystem::path& path) {
        std::uint64_t total = 0;
        for (const auto& entry : std::filesystem::recursive_directory_iterator(path)) {
            if (entry.is_regular_file()) {
                total += entry.file_size();
            }
        }
        return total;
    }

    /// @note 只计数，不保留 payload，避免大消息读回时占数百 MB。
    std::map<std::string, std::size_t> count_messages_by_topic(const std::filesystem::path& path) {
        mcap::McapReader reader;
        if (!reader.open(path.string()).ok()) {
            throw std::runtime_error("cannot open " + path.string());
        }
        std::map<std::string, std::size_t> counts;
        auto                               view = reader.readMessages();
        for (auto iterator = view.begin(); iterator != view.end(); ++iterator) {
            ++counts[iterator->channel->topic];
        }
        if (!view.status().ok()) {
            throw std::runtime_error("reader iteration failed: " + view.status().message);
        }
        reader.close();
        return counts;
    }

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

    /// @details 单 topic 合成发布端。先等至少一个订阅者出现再开始计时，把 DDS 发现和建链时间
    ///          排除在发布速率之外；wait_s 内等不到就失败退出。published 是 publish() 调用数，
    ///          不是订阅端收到数，丢包由脚本拿它和录制数相减得出。
    int run_publisher(
        const std::string& topic,
        std::size_t        payload_bytes,
        double             rate_hz,
        double             duration_s,
        double             wait_s
    ) {
        if (payload_bytes < 8) {
            std::cerr << "payload bytes must be at least 8\n";
            return 2;
        }
        rclcpp::init(0, nullptr);
        auto node      = rclcpp::Node::make_shared("ros2_bench_publisher");
        auto publisher = node->create_publisher<std_msgs::msg::UInt8MultiArray>(
            topic,
            rclcpp::QoS(10).reliable()
        );

        const auto wait_deadline = std::chrono::steady_clock::now() +
                                   std::chrono::duration_cast<std::chrono::steady_clock::duration>(
                                       std::chrono::duration<double>(wait_s)
                                   );
        while (publisher->get_subscription_count() == 0 &&
               std::chrono::steady_clock::now() < wait_deadline) {
            std::this_thread::sleep_for(20ms);
        }
        if (publisher->get_subscription_count() == 0) {
            std::cerr << "publisher timed out waiting for a subscriber\n";
            rclcpp::shutdown();
            return 1;
        }

        std_msgs::msg::UInt8MultiArray message;
        message.data.assign(payload_bytes, 0xA5);
        const auto    start = std::chrono::steady_clock::now();
        const auto    end = start + std::chrono::duration_cast<std::chrono::steady_clock::duration>(
                                        std::chrono::duration<double>(duration_s)
                                    );
        std::uint64_t published = 0;
        while (std::chrono::steady_clock::now() < end) {
            std::memcpy(message.data.data(), &published, sizeof(published));
            publisher->publish(message);
            ++published;
            if (rate_hz > 0) {
                /// @details 按已发条数对齐到 start + n/rate，单次 publish 偏慢不会累积漂移；但若
                ///          publish 持续慢于周期，sleep_until 立即返回，实际速率会低于 rate_hz。
                const auto offset =
                    std::chrono::duration<double>(static_cast<double>(published) / rate_hz);
                std::this_thread::sleep_until(
                    start + std::chrono::duration_cast<std::chrono::steady_clock::duration>(offset)
                );
            }
        }
        const auto elapsed = std::chrono::duration_cast<std::chrono::nanoseconds>(
                                 std::chrono::steady_clock::now() - start
        )
                                 .count();
        if (!publisher->wait_for_all_acked(std::chrono::seconds(10))) {
            throw std::runtime_error("publisher ACK timeout");
        }
        std::cout << "publisher published=" << published << " bytes=" << published * payload_bytes
                  << " elapsed_ns=" << elapsed << '\n';
        rclcpp::shutdown();
        return 0;
    }

    /// @details realistic 画像：每个 topic 一个发布线程，共用同一个 start 做速率对齐。线程创建
    ///          有先后，晚起的线程会连续 publish 追到当前进度，所以结束时间一致，各 topic 的
    ///          条数可能有少量差异。逐 topic 的条数行供脚本在 ALLOW_DROP=1 时比对。
    int run_publisher_realistic(double duration_s, double wait_s) {
        rclcpp::init(0, nullptr);
        auto        node  = rclcpp::Node::make_shared("ros2_bench_realistic_publisher");
        const auto& specs = realistic_topics();

        struct Job {
            const RealisticTopic* spec = nullptr;
            std::function<void()> publish;
            std::uint64_t         count = 0;
            std::thread           thread;
        };
        std::vector<Job> jobs;
        jobs.reserve(specs.size());
        std::vector<std::shared_ptr<rclcpp::PublisherBase>> publishers;
        publishers.reserve(specs.size());

        auto add_job = [&](const RealisticTopic& spec, auto publisher, auto message) {
            Job job;
            job.spec    = &spec;
            job.publish = [publisher, message]() { publisher->publish(*message); };
            publishers.push_back(publisher);
            jobs.push_back(std::move(job));
        };

        for (const auto& spec : specs) {
            const auto qos =
                spec.reliable ? rclcpp::QoS(10).reliable() : rclcpp::QoS(10).best_effort();
            if (spec.type == "sensor_msgs/msg/Image") {
                auto publisher = node->create_publisher<sensor_msgs::msg::Image>(spec.topic, qos);
                auto message   = std::make_shared<sensor_msgs::msg::Image>();
                message->header.frame_id = spec.topic;
                message->height          = spec.height;
                message->width           = spec.width;
                message->encoding        = "rgb8";
                message->is_bigendian    = 0;
                message->step            = spec.width * 3;
                message->data.assign(spec.payload_bytes, 0xA5);
                add_job(spec, publisher, message);
            } else if (spec.type == "sensor_msgs/msg/JointState") {
                auto publisher =
                    node->create_publisher<sensor_msgs::msg::JointState>(spec.topic, qos);
                auto message = std::make_shared<sensor_msgs::msg::JointState>();
                for (std::uint32_t index = 0; index < spec.joint_count; ++index) {
                    message->name.push_back("joint_" + std::to_string(index + 1));
                }
                message->position.assign(spec.joint_count, 0.0);
                message->velocity.assign(spec.joint_count, 0.0);
                message->effort.assign(spec.joint_count, 0.0);
                add_job(spec, publisher, message);
            } else if (spec.type == "nav_msgs/msg/Odometry") {
                auto publisher = node->create_publisher<nav_msgs::msg::Odometry>(spec.topic, qos);
                auto message   = std::make_shared<nav_msgs::msg::Odometry>();
                message->header.frame_id = "odom";
                message->child_frame_id  = "base_link";
                std::fill(message->pose.covariance.begin(), message->pose.covariance.end(), 0.0);
                std::fill(message->twist.covariance.begin(), message->twist.covariance.end(), 0.0);
                add_job(spec, publisher, message);
            } else if (spec.type == "sensor_msgs/msg/PointCloud2") {
                auto publisher =
                    node->create_publisher<sensor_msgs::msg::PointCloud2>(spec.topic, qos);
                auto message             = std::make_shared<sensor_msgs::msg::PointCloud2>();
                message->header.frame_id = spec.topic;
                message->height          = 1;
                message->width           = spec.point_count;
                message->fields.resize(4);
                const char* names[] = {"x", "y", "z", "intensity"};
                for (std::size_t index = 0; index < 4; ++index) {
                    message->fields[index].name     = names[index];
                    message->fields[index].offset   = static_cast<std::uint32_t>(index * 4);
                    message->fields[index].datatype = sensor_msgs::msg::PointField::FLOAT32;
                    message->fields[index].count    = 1;
                }
                message->is_bigendian = false;
                message->point_step   = 16;
                message->row_step     = static_cast<std::uint32_t>(spec.point_count * 16);
                message->is_dense     = true;
                message->data.assign(spec.payload_bytes, 0xA5);
                add_job(spec, publisher, message);
            } else {
                throw std::runtime_error("unknown realistic topic type: " + spec.type);
            }
        }

        const auto wait_deadline = std::chrono::steady_clock::now() +
                                   std::chrono::duration_cast<std::chrono::steady_clock::duration>(
                                       std::chrono::duration<double>(wait_s)
                                   );
        /// @details 等所有 topic 都有订阅者再开跑；只要有一个 topic 没人订阅就整体超时失败，
        ///          避免某一路空录却仍被当成“零丢包”的结果。
        bool ready = false;
        while (std::chrono::steady_clock::now() < wait_deadline) {
            ready = std::all_of(publishers.begin(), publishers.end(), [](const auto& publisher) {
                return publisher->get_subscription_count() > 0;
            });
            if (ready) {
                break;
            }
            std::this_thread::sleep_for(20ms);
        }
        if (!ready) {
            std::cerr << "publisher timed out waiting for subscribers\n";
            rclcpp::shutdown();
            return 1;
        }

        /// @note start 在订阅者就绪后才取，发现和建链时间不计入 elapsed_ns。
        const auto start = std::chrono::steady_clock::now();
        try {
            for (auto& job : jobs) {
                job.thread = std::thread([&job, start, duration_s] {
                    const auto end =
                        start + std::chrono::duration_cast<std::chrono::steady_clock::duration>(
                                    std::chrono::duration<double>(duration_s)
                                );
                    while (std::chrono::steady_clock::now() < end) {
                        job.publish();
                        ++job.count;
                        if (job.spec->rate_hz > 0) {
                            const auto offset = std::chrono::duration<double>(
                                static_cast<double>(job.count) / job.spec->rate_hz
                            );
                            std::this_thread::sleep_until(
                                start +
                                std::chrono::duration_cast<std::chrono::steady_clock::duration>(
                                    offset
                                )
                            );
                        }
                    }
                });
            }
        } catch (...) {
            for (auto& job : jobs) {
                if (job.thread.joinable()) {
                    job.thread.join();
                }
            }
            throw;
        }
        for (auto& job : jobs) {
            if (job.thread.joinable()) {
                job.thread.join();
            }
        }
        const auto elapsed = std::chrono::duration_cast<std::chrono::nanoseconds>(
                                 std::chrono::steady_clock::now() - start
        )
                                 .count();
        for (const auto& publisher : publishers) {
            if (!publisher->wait_for_all_acked(std::chrono::seconds(10))) {
                throw std::runtime_error("realistic publisher ACK timeout");
            }
        }
        std::uint64_t total = 0;
        std::uint64_t bytes = 0;
        for (const auto& job : jobs) {
            total += job.count;
            bytes += job.count * job.spec->payload_bytes;
            std::cout << "publisher_topic " << job.spec->topic << " " << job.count << " "
                      << job.spec->payload_bytes << '\n';
        }
        std::cout << "publisher published=" << total << " bytes=" << bytes
                  << " elapsed_ns=" << elapsed << '\n';
        rclcpp::shutdown();
        return 0;
    }

    /// @details 自研路径：同一进程里起 PluginRuntime，加载 ros2_source 模块后启动录制流程，固定
    ///          sleep 一个录制窗口，再 runtime.stop()。这里不做消息级同步，窗口长度必须由调用方
    ///          （脚本）设得足够长。StartContext 的 required_free_bytes=0 跳过磁盘余量预检。
    int record_with_source(
        const std::filesystem::path& module_path,
        const std::filesystem::path& output_dir,
        double                       record_s,
        Ros2SourceOptions            options
    ) {
        rclcpp::init(0, nullptr);
        std::error_code ignored;
        std::filesystem::remove_all(output_dir / "ours", ignored);
        std::filesystem::create_directories(output_dir);

        robot_mcap::RecorderOptions recorder_options;
        recorder_options.parent_directory = output_dir;
        recorder_options.session_id       = "ours";
        /// @details 自研队列固定 64 MiB（代码配置值）。README 记录 rosbag2 Jazzy 默认 cache 100
        /// MiB、
        ///          双缓冲约 200 MiB，两边内存预算不同，丢包数不能当作等内存条件下的对比。
        recorder_options.queue_byte_limit = 64ULL * 1024 * 1024;
        auto recorder = std::make_shared<robot_mcap::Recorder>(recorder_options);
        auto sink     = std::make_shared<robot_mcap::CoreRecordingSink>(recorder);
        auto flow =
            std::make_shared<robot_mcap::RecordingFlow>(robot_mcap::StartContext{output_dir, 0});
        auto config      = std::make_shared<ConfigHolder>(options);
        auto diagnostics = std::make_shared<Ros2DiagnosticsLog>();
        auto stats       = std::make_shared<Ros2SourceStats>();

        robot_mcap::PluginRuntime runtime;
        check_ok(runtime.bind_host_service<robot_mcap::IRecordingSink>(sink, "IRecordingSink"));
        check_ok(runtime.bind_host_service<IRos2SourceConfig>(config, "IRos2SourceConfig"));
        check_ok(runtime.bind_host_service<IRos2Diagnostics>(diagnostics, "IRos2Diagnostics"));
        check_ok(runtime.bind_host_service<IRos2SourceStats>(stats, "IRos2SourceStats"));
        check_ok(
            runtime.add_plugin_factory("recording_flow", robot_mcap::recording_flow_factory(flow))
        );
        /// @note 模块路径由脚本传入，ros2_source 与 bench 分开构建；加载失败会抛异常。
        check_ok(runtime.load_plugin_module(module_path));
        /// @details start 的 ID 集合不表示顺序，PluginRuntime 按依赖解析：recording_flow 先启动，
        ///          ros2_source 激活时 flow 已处于 recording 状态。
        check_ok(runtime.start({"ros2_source", "recording_flow"}));

        /// @details 录制窗口与发布时长：脚本传 WAIT + DURATION + 5 秒，保证即使发布端用满 wait_s
        ///          才发现订阅者，录制也不会先于发布结束。这里只 sleep，不感知发布端实际状态。
        std::this_thread::sleep_for(std::chrono::duration<double>(record_s));
        /// @details stop_ns 从 runtime.stop() 前计到 metadata.yaml 写完：包含停止插件、等待在途
        ///          回调、排空队列、MCAP 收尾、发布清单和 ROS 元数据。rosbag2 一侧的口径是 SIGINT
        ///          到进程退出（ros2_compare.sh 的 stop_process），两者边界不同，不能比倍数。
        ///          自研只有单写线程，停止至少要等它排空（代码结构事实）；排空和文件写入各占
        ///          多少没有剖析，不能把 stop 差异直接归因到单线程。
        const auto                          stop_start = std::chrono::steady_clock::now();
        const robot_mcap::RuntimeStopResult stopped    = runtime.stop();
        if (!stopped.ok()) {
            std::cerr << "runtime stop failed\n";
            return 1;
        }
        if (!flow->result().stop.has_value() || !flow->result().stop->ok()) {
            std::cerr << "recording flow stop failed\n";
            return 1;
        }

        const auto session = output_dir / "ours";
        check_ok(Ros2MetadataWriter().write(session, options, *diagnostics));
        const auto  stop_ns  = std::chrono::duration_cast<std::chrono::nanoseconds>(
                                   std::chrono::steady_clock::now() - stop_start
        )
                                   .count();
        const auto  counts   = count_messages_by_topic(session / "data_0000.mcap");
        std::size_t recorded = 0;
        for (const auto& [topic, count] : counts) {
            recorded += count;
            std::cout << "ours_topic " << topic << " " << count << '\n';
        }
        /// @details recorded 是 MCAP 读回条数，received 只统计 ros2_source 成功 submit 的条数。
        ///          两者相等说明录制队列没有丢消息，此时 published - received 的差额落在
        ///          DDS/订阅侧。这个判断是实测口径（README 据此定位 9p 试跑的丢包），rosbag2
        ///          没有接收计数。
        std::size_t received = 0;
        for (const auto& option : options.topics) {
            received += stats->count(option.topic);
        }
        const auto file_bytes = std::filesystem::file_size(session / "data_0000.mcap");
        std::cout << "ours recorded=" << recorded << " received=" << received
                  << " file_bytes=" << file_bytes << " session_bytes=" << directory_bytes(session)
                  << " stop_ns=" << stop_ns << '\n';
        rclcpp::shutdown();
        return 0;
    }

    /// @note 单 topic 录制，供脚本与 publish 配对。
    int run_record_ours(
        const std::filesystem::path& module_path,
        const std::filesystem::path& output_dir,
        const std::string&           topic,
        double                       record_s
    ) {
        Ros2SourceOptions options;
        Ros2TopicOption   topic_option;
        topic_option.topic = topic;
        topic_option.type  = kTopicType;
        /// @details 录制端先于发布端启动：required=false 让预检不等 topic，ros2_source 的 200 ms
        ///          发现定时器会在 topic 出现后补订阅；allow_late 只在 required=true 时影响预检。
        topic_option.required   = false;
        topic_option.allow_late = true;
        /// @details depth 10 + reliable + 非 transient_local，与 run_publisher 的
        /// QoS(10).reliable()
        ///          兼容；订阅端请求 transient_local 而发布端不是 latched 会 QoS 不兼容。
        topic_option.qos = Ros2Qos{10, true, false};
        options.topics.push_back(topic_option);
        return record_with_source(module_path, output_dir, record_s, std::move(options));
    }

    /// @details realistic 录制：每个 topic 的 QoS 取自 spec，与 publish-realistic 的发布端一致；
    ///          required/allow_late 的说明同 run_record_ours。
    int run_record_ours_realistic(
        const std::filesystem::path& module_path,
        const std::filesystem::path& output_dir,
        double                       record_s
    ) {
        Ros2SourceOptions options;
        for (const auto& spec : realistic_topics()) {
            Ros2TopicOption topic_option;
            topic_option.topic      = spec.topic;
            topic_option.type       = spec.type;
            topic_option.required   = false;
            topic_option.allow_late = true;
            topic_option.qos        = Ros2Qos{10, spec.reliable, false};
            options.topics.push_back(topic_option);
        }
        return record_with_source(module_path, output_dir, record_s, std::move(options));
    }

    int verify_single(
        const std::filesystem::path& directory,
        const std::string&           topic,
        std::size_t                  payload,
        std::uint64_t                published
    ) {
        std::vector<bool>                                     seen(published, false);
        std::uint64_t                                         recorded = 0;
        rclcpp::Serialization<std_msgs::msg::UInt8MultiArray> serialization;
        for (const auto& entry : std::filesystem::recursive_directory_iterator(directory)) {
            if (entry.path().extension() != ".mcap")
                continue;
            mcap::McapReader reader;
            const auto       opened = reader.open(entry.path().string());
            if (!opened.ok())
                throw std::runtime_error(opened.message);
            for (const auto& view : reader.readMessages([](const mcap::Status& status) {
                     throw std::runtime_error(status.message);
                 })) {
                if (view.channel->topic != topic)
                    throw std::runtime_error("unexpected topic");
                rclcpp::SerializedMessage serialized(view.message.dataSize);
                auto&                     raw = serialized.get_rcl_serialized_message();
                std::memcpy(raw.buffer, view.message.data, view.message.dataSize);
                raw.buffer_length = view.message.dataSize;
                std_msgs::msg::UInt8MultiArray message;
                serialization.deserialize_message(&serialized, &message);
                if (message.data.size() != payload || payload < 8)
                    throw std::runtime_error("payload size");
                std::uint64_t sequence;
                std::memcpy(&sequence, message.data.data(), sizeof(sequence));
                if (sequence >= published || seen[sequence])
                    throw std::runtime_error("duplicate/invalid sequence");
                if (!std::all_of(
                        message.data.begin() + 8,
                        message.data.end(),
                        [](std::uint8_t value) { return value == 0xA5; }
                    )) {
                    throw std::runtime_error("payload corruption");
                }
                seen[sequence] = true;
                ++recorded;
            }
        }
        std::cout << "verified recorded=" << recorded << " missing=" << published - recorded
                  << " duplicates=0 corrupt=0\n";
        return recorded > 0 ? 0 : 1;
    }

}  // namespace

/// @brief 程序入口。
/// @param argc 参数个数。
/// @param argv 参数数组。
/// @return 进程退出码。
int main(int argc, char** argv) {
    try {
        if (argc < 2) {
            std::cerr
                << "usage:\n"
                << "  ros2_bench publish <topic> <payload_bytes> <rate_hz> <duration_s> <wait_s>\n"
                << "  ros2_bench record-ours <module_path> <output_dir> <topic> <record_s>\n"
                << "  ros2_bench publish-realistic <duration_s> <wait_s>\n"
                << "  ros2_bench record-ours-realistic <module_path> <output_dir> <record_s>\n"
                << "  ros2_bench list-topics\n"
                << "  ros2_bench verify-single <directory> <topic> <payload> <published>\n";
            return 2;
        }
        const std::string mode = argv[1];
        if (mode == "verify-single") {
            if (argc != 6)
                throw std::runtime_error("verify-single <directory> <topic> <payload> <published>");
            return verify_single(argv[2], argv[3], std::stoull(argv[4]), std::stoull(argv[5]));
        }
        if (mode == "list-topics") {
            /// @note 输出被 ros2_compare.sh 用来取 realistic topic 列表，脚本不复制 topic 名。
            for (const auto& spec : realistic_topics()) {
                std::cout << spec.topic << '\n';
            }
            return 0;
        }
        if (mode == "publish") {
            if (argc != 7) {
                std::cerr << "publish expects topic payload_bytes rate_hz duration_s wait_s\n";
                return 2;
            }
            return run_publisher(
                argv[2],
                std::stoull(argv[3]),
                std::stod(argv[4]),
                std::stod(argv[5]),
                std::stod(argv[6])
            );
        }
        if (mode == "record-ours") {
            if (argc != 6) {
                std::cerr << "record-ours expects module_path output_dir topic record_s\n";
                return 2;
            }
            return run_record_ours(argv[2], argv[3], argv[4], std::stod(argv[5]));
        }
        if (mode == "publish-realistic") {
            if (argc != 4) {
                std::cerr << "publish-realistic expects duration_s wait_s\n";
                return 2;
            }
            return run_publisher_realistic(std::stod(argv[2]), std::stod(argv[3]));
        }
        if (mode == "record-ours-realistic") {
            if (argc != 5) {
                std::cerr << "record-ours-realistic expects module_path output_dir record_s\n";
                return 2;
            }
            return run_record_ours_realistic(argv[2], argv[3], std::stod(argv[4]));
        }
        std::cerr << "unknown mode: " << mode << '\n';
        return 2;
    } catch (const std::exception& exception) {
        std::cerr << "ros2_bench failed: " << exception.what() << '\n';
        return 1;
    }
}
