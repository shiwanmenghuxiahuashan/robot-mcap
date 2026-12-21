#include <algorithm>
#include <atomic>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <rclcpp/executors/single_threaded_executor.hpp>
#include <rclcpp/generic_subscription.hpp>
#include <rclcpp/message_info.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp/serialized_message.hpp>
#include <rclcpp/typesupport_helpers.hpp>
#include <stdexcept>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include "robot_mcap/plugin_runtime.hpp"
#include "robot_mcap/recording_flow.hpp"
#include "ros2_adapter.hpp"

/// @file
/// @brief ROS 2 数据源原生模块：发现配置的 topic，用 GenericSubscription 接收 CDR 原始字节，
///        经 IMessageSink::submit_copy 交给核心；自身不写 MCAP。
/// @details executor、订阅和 TopicState 的生命周期都约束在这个文件内；核心不认识 ROS，两者
///          只通过 IMessageSink、IRecordingStatus 和 IPrecheckRegistry 交互。

namespace robot_mcap::ros2 {
    namespace {

        /// @brief 本进程 system_clock 的 Unix epoch 纳秒；rmw 不提供接收时间戳时用它回退。
        std::uint64_t now_ns() {
            const auto now = std::chrono::system_clock::now().time_since_epoch();
            return static_cast<std::uint64_t>(
                std::chrono::duration_cast<std::chrono::nanoseconds>(now).count()
            );
        }

        class Ros2SourcePlugin;

        /// @brief 把插件预检接入 IPrecheckRegistry。
        /// @details 预检在 RecordingFlow::start() 内、核心启动之前运行，此时数据源的
        ///          executor 线程尚未创建，可以安全直接读 node_ 的 topic 图并写
        ///          present_at_start。
        class Ros2Precheck final : public IPrecheck {
           public:
            explicit Ros2Precheck(Ros2SourcePlugin* plugin) : plugin_(plugin) {
            }
            PrecheckResult run(const StartContext&) override;

           private:
            Ros2SourcePlugin* plugin_;
        };

        /// @brief 一次录制对应一个插件实例。
        /// @details apply() 建节点、缓存 Schema、注册预检和关停动作；activate() 才启动发现
        ///          定时器和 executor 线程开始生产。
        class Ros2SourcePlugin final : public robot_mcap::IPlugin {
           public:
            Ros2SourcePlugin() = default;
            /// @brief 兜底关停，正常路径已由 Scope 的 stop/wait/cleanup 完成，这里必须幂等。
            /// @note cancel() 可从任意线程调用；订阅和节点在析构函数体之后才释放。
            ~Ros2SourcePlugin() override {
                stopping_.store(true);
                if (executor_) {
                    executor_->cancel();
                }
                if (discovery_timer_) {
                    discovery_timer_->cancel();
                }
                if (executor_thread_.joinable()) {
                    executor_thread_.join();
                }
            }

            /// @note 六个服务都必需：配置、诊断、计数由宿主绑定，IMessageSink、
            ///       IRecordingStatus、IPrecheckRegistry 由 RecordingFlowPlugin 提供。依赖排序
            ///       保证 flow 先 apply/activate，因此 activate() 时核心已在录制（仍检查
            ///       recording() 以防直接调用或装配异常）。
            PluginDescriptor describe() const override {
                PluginDescriptor descriptor;
                descriptor.id = "ros2_source";
                descriptor.
                    requires
                = {
                    require_service<IRos2SourceConfig>("IRos2SourceConfig"),
                    require_service<IRos2Diagnostics>("IRos2Diagnostics"),
                    require_service<IRos2SourceStats>("IRos2SourceStats"),
                    require_service<robot_mcap::IMessageSink>("IMessageSink"),
                    require_service<robot_mcap::IRecordingStatus>("IRecordingStatus"),
                    require_service<robot_mcap::IPrecheckRegistry>("IPrecheckRegistry"),
                };
                return descriptor;
            }

            /// @note 装配阶段：取服务、加载每个 topic 的 Schema、创建节点、注册关停回调。
            ///       load_message_schema 返回失败只记诊断并继续，required topic 会在预检阶段导致
            ///       启动失败；加载、建节点或注册预检抛出的异常则中止 apply，由 runtime 回滚。
            void apply(Context& context, Scope& scope) override {
                config_                = context.require<IRos2SourceConfig>();
                diagnostics_           = context.require<IRos2Diagnostics>();
                stats_                 = context.require<IRos2SourceStats>();
                sink_                  = context.require<robot_mcap::IMessageSink>();
                status_                = context.require<robot_mcap::IRecordingStatus>();
                auto precheck_registry = context.require<robot_mcap::IPrecheckRegistry>();

                for (const auto& option : config_->options().topics) {
                    TopicState state;
                    state.option = option;
                    state.schema = load_message_schema(option.type);
                    if (!state.schema.ok()) {
                        diagnostics_->add(
                            {"ros2_schema_error",
                             "error",
                             option.topic,
                             std::nullopt,
                             state.schema.error,
                             "reject_topic_and_continue"}
                        );
                    }
                    topics_.push_back(std::move(state));
                }

                /// @note 进程内自增后缀让多个插件实例（测试或并行录制）的节点名互不相同。
                ///       rcl 未强制节点名唯一，同域重名时可能替换已有同名节点而非创建失败。
                static std::atomic<std::uint64_t> node_counter{0};
                std::string                       node_name = config_->options().node_name;
                if (node_name.empty()) {
                    node_name = "robot_mcap_ros2_source";
                }
                node_name += "_" + std::to_string(node_counter.fetch_add(1) + 1);
                node_ = std::make_shared<rclcpp::Node>(node_name);

                /// @note 与 runtime 关停四阶段对应：stop 取消定时器和 executor（停止生产），
                ///       wait join executor 线程，cleanup 在 flow finalize（核心停写）之后释放
                ///       订阅和节点。订阅必须在 join 之后释放，否则回调会访问已销毁状态。
                scope.on_stop([this] { stop_executor(); });
                scope.on_wait([this] { join_executor(); });
                scope.on_cleanup([this] { cleanup(); });
                scope.own(precheck_registry
                              ->add("ros2_required_topics", std::make_shared<Ros2Precheck>(this)));
            }

            /// @note 前置条件：flow 已 activate 并启动 Recorder（recording() 为 true）。先同步
            ///       发现一次，再起 200 ms 墙钟定时器和单线程 executor：定时器补订阅晚出现的
            ///       topic（发现延迟上界约 200 ms），executor 串行执行定时器与订阅回调。创建
            ///       线程之前的检查失败直接返回 Status，之后的失败由 runtime 回滚。
            Status activate() override {
                if (!status_->recording()) {
                    return {"ros2_source_activate", {}, "recording flow is not started"};
                }
                if (!node_) {
                    return {"ros2_source_activate", {}, "ROS node was not created"};
                }
                executor_ = std::make_shared<rclcpp::executors::SingleThreadedExecutor>();
                executor_->add_node(node_);
                discover();
                discovery_timer_ = node_->create_wall_timer(std::chrono::milliseconds(200), [this] {
                    discover();
                });
                executor_thread_ = std::thread([this] {
                    try {
                        executor_->spin();
                    } catch (...) {
                    }
                });
                return {};
            }

            /// @note 在 Recorder::start() 之前运行，最多等 2 秒让 required topic 完成 DDS 发现。
            ///       allow_late 的 required topic 不阻塞启动，留给 discover() 补订阅。判定项：
            ///       Schema 可用、typesupport 可加载、topic 存在且类型唯一匹配。不检查发布端 QoS
            ///       与配置的兼容性：reliable 订阅与 best_effort 发布端在 DDS 层不匹配，这段代码
            ///       不会报错，表现为一条消息都收不到。
            PrecheckResult precheck() {
                using clock         = std::chrono::steady_clock;
                const auto deadline = clock::now() + std::chrono::seconds(2);
                /// @note 20 ms 轮询、2 秒上限：兼顾 DDS 发现延迟和启动延迟；超时后不再等待，
                ///       由下面逐项检查给出具体失败原因。轮询只等待 required 且 allow_late 为
                ///       false 的 topic。
                for (;;) {
                    const auto graph = node_ ? node_->get_topic_names_and_types()
                                             : std::map<std::string, std::vector<std::string>>{};
                    bool       all_required_present = true;
                    for (auto& state : topics_) {
                        if (!state.option.required) {
                            continue;
                        }
                        const auto entry = graph.find(state.option.topic);
                        if (entry == graph.end() || std::find(
                                                        entry->second.begin(),
                                                        entry->second.end(),
                                                        state.option.type
                                                    ) == entry->second.end()) {
                            if (state.option.allow_late) {
                                continue;
                            }
                            all_required_present = false;
                            break;
                        }
                    }
                    if (all_required_present || clock::now() >= deadline) {
                        break;
                    }
                    std::this_thread::sleep_for(std::chrono::milliseconds(20));
                }

                const auto graph = node_ ? node_->get_topic_names_and_types()
                                         : std::map<std::string, std::vector<std::string>>{};
                for (auto& state : topics_) {
                    const std::string name = state.option.topic;
                    if (!state.schema.ok()) {
                        if (state.option.required) {
                            return {
                                "",
                                false,
                                "message definition unavailable for " + name + ": " +
                                    state.schema.error
                            };
                        }
                        continue;
                    }
                    /// @note 只验证类型支持库能加载，不保留句柄；创建 generic subscription 时会
                    ///       再次按类型名加载。可选 topic 的失败降级为诊断。
                    try {
                        (void)rclcpp::get_typesupport_library(
                            state.option.type,
                            "rosidl_typesupport_cpp"
                        );
                    } catch (const std::exception& exception) {
                        if (state.option.required) {
                            return {
                                "",
                                false,
                                "type support unavailable for " + name + " (" + state.option.type +
                                    "): " + exception.what()
                            };
                        }
                        diagnostics_->add(
                            {"ros2_type_support_missing",
                             "warning",
                             name,
                             now_ns(),
                             exception.what(),
                             "skip_topic"}
                        );
                        continue;
                    }

                    const auto entry = graph.find(name);
                    if (entry == graph.end()) {
                        if (state.option.required && state.option.allow_late) {
                            diagnostics_->add(
                                {"ros2_topic_late_allowed",
                                 "warning",
                                 name,
                                 now_ns(),
                                 "required topic is not present at start; configured to allow late "
                                 "appearance",
                                 "wait_for_topic"}
                            );
                            continue;
                        }
                        if (state.option.required) {
                            return {"", false, "required topic is missing: " + name};
                        }
                        continue;
                    }
                    /// @note 同名 topic 出现多个类型或与配置不符都视为冲突：无法确定 CDR 对应
                    ///       哪个类型，required 直接失败，可选跳过并留诊断。
                    const bool expected =
                        std::find(entry->second.begin(), entry->second.end(), state.option.type) !=
                        entry->second.end();
                    if (!expected || entry->second.size() > 1) {
                        const std::string detail =
                            "topic type conflict for " + name + ": expected " + state.option.type;
                        if (state.option.required) {
                            return {"", false, detail};
                        }
                        diagnostics_->add(
                            {"ros2_topic_type_conflict",
                             "warning",
                             name,
                             now_ns(),
                             detail,
                             "skip_topic"}
                        );
                        continue;
                    }
                    /// @note 记录预检时已存在的 topic，供 discover() 区分晚出现并只报一次诊断。
                    state.present_at_start = true;
                }
                return {"", true, {}};
            }

           private:
            /// @brief 每个配置 topic 的运行时状态。
            /// @details option/schema 在 apply() 后只读；present_at_start 在预检阶段写一次；
            ///          其余字段只由 executor 线程修改（activate() 在启动线程之前的首次
            ///          discover() 也在同一控制路径完成），因此不需要加锁。
            struct TopicState {
                Ros2TopicOption option;
                SchemaText      schema;
                bool            present_at_start = false;
                bool            subscribed       = false;
                /// @note *_reported 把会反复触发的诊断限制为每个 topic 一条。
                bool                                   late_reported       = false;
                bool                                   conflict_reported   = false;
                bool                                   queue_full_reported = false;
                robot_mcap::ChannelId                  channel             = 0;
                rclcpp::GenericSubscription::SharedPtr subscription;
            };

            /// @brief 定时器回调（executor 线程）：重扫 topic 图，为刚出现或类型已匹配的
            ///        topic 建订阅。
            /// @details 每个 topic 最多成功订阅一次；stopping_ 由宿主线程置位，用于让回调尽早
            ///          退出，但正在进行的这一轮仍可能完成。首次同步 discover() 在 executor
            ///          线程启动前由 activate() 调用。
            void discover() {
                if (stopping_.load() || !node_) {
                    return;
                }
                const auto graph = node_->get_topic_names_and_types();
                for (std::size_t index = 0; index < topics_.size(); ++index) {
                    auto&      state = topics_[index];
                    const auto entry = graph.find(state.option.topic);
                    if (entry == graph.end()) {
                        continue;
                    }
                    const auto& types = entry->second;
                    const bool  expected =
                        std::find(types.begin(), types.end(), state.option.type) != types.end();
                    /// @note 类型不唯一时不能把 CDR 交给错误的 Schema；诊断只报一次，之后类型
                    ///       恢复唯一仍会订阅。
                    if (!expected || types.size() > 1) {
                        if (!state.conflict_reported) {
                            diagnostics_->add(
                                {"ros2_topic_type_conflict",
                                 "warning",
                                 state.option.topic,
                                 now_ns(),
                                 "discovered types do not uniquely match " + state.option.type,
                                 "skip_topic"}
                            );
                            state.conflict_reported = true;
                        }
                        continue;
                    }
                    if (state.subscribed) {
                        continue;
                    }
                    if (!create_subscription(index)) {
                        continue;
                    }
                    if (!state.present_at_start && !state.late_reported) {
                        diagnostics_->add(
                            {"ros2_topic_late",
                             "warning",
                             state.option.topic,
                             now_ns(),
                             "topic appeared after recording started",
                             "subscribe_late"}
                        );
                        state.late_reported = true;
                    }
                }
            }

            /// @note 先用同一份 Schema 注册 MCAP channel，再创建通用订阅；channel id 固定后
            ///       回调只引用它。已知副作用：订阅创建失败时 channel 已经注册，会留下一个
            ///       0 消息的通道。Schema 无效、注册失败或订阅创建失败都只记诊断并返回 false；
            ///       定时器每 200 ms 重试，因此这些诊断可能重复追加；订阅成功后 discover()
            ///       跳过该 topic，不再重试。
            bool create_subscription(std::size_t index) {
                auto& state = topics_[index];
                if (!state.schema.ok()) {
                    diagnostics_->add(
                        {"ros2_schema_error",
                         "error",
                         state.option.topic,
                         now_ns(),
                         state.schema.error,
                         "skip_topic"}
                    );
                    return false;
                }
                /// @note CDR 载荷不统一携带可用的时间字段，适配层也不解码消息；发布时间只能
                ///       来自 rmw source timestamp（Humble 回调没有 MessageInfo，始终留空）。
                ///       用 PerMessage 允许部分消息有源时间、其余由核心回填 log_time 并在
                ///       timing.ndjson 标记回填行。metadata 带 offered_qos_profiles：
                ///       metadata.yaml 不在时（例如只拷贝了 .mcap），rosbag2 从 Channel 记录里
                ///       恢复回放 QoS。
                const robot_mcap::ChannelSpec spec{
                    state.option.topic,
                    "cdr",
                    robot_mcap::SchemaSpec{
                        state.schema.type,
                        state.schema.encoding,
                        state.schema.data
                    },
                    robot_mcap::PublishTimePolicy::PerMessage,
                    {{"offered_qos_profiles", offered_qos_profiles_yaml(state.option.qos)}}
                };
                const Status registered = sink_->register_channel(spec, state.channel);
                if (!registered.ok()) {
                    diagnostics_->add(
                        {"ros2_channel_registration_failed",
                         "error",
                         state.option.topic,
                         now_ns(),
                         registered.operation + ": " + registered.detail,
                         "skip_topic"}
                    );
                    return false;
                }
                try {
                    /// @note 消息 shared_ptr 由 executor 持有到回调返回；submit_copy 在返回前
                    ///       复制字节，因此回调不保存它。index 是 apply() 时 topics_ 的固定下标。
                    state.subscription = node_->create_generic_subscription(
                        state.option.topic,
                        state.option.type,
                        state.option.qos.to_rclcpp(),
#ifdef ROBOT_MCAP_ROS2_HUMBLE
                        [this, index](std::shared_ptr<rclcpp::SerializedMessage> message) {
                            /// @note Humble generic subscriptions do not expose middleware
                            /// timestamps.
                            const rclcpp::MessageInfo info{rmw_message_info_t {}};
                            on_message(index, message, info);
                        }
                    );
#else
                        [this, index](
                            std::shared_ptr<rclcpp::SerializedMessage> message,
                            const rclcpp::MessageInfo&                 info
                        ) { on_message(index, message, info); }
                    );
#endif
                } catch (const std::exception& exception) {
                    diagnostics_->add(
                        {"ros2_subscription_failed",
                         "error",
                         state.option.topic,
                         now_ns(),
                         exception.what(),
                         "skip_topic"}
                    );
                    return false;
                }
                state.subscribed = true;
                return true;
            }

            /// @brief 单线程 executor 保证回调串行，state 的计数和 *_reported 标志无需原子。
            /// @details log_time 是采集入口时间：优先 rmw 的 received_timestamp（Unix epoch
            ///          纳秒），中间件填 0 时回退 now_ns()；Humble 回调没有 MessageInfo，传入
            ///          零初始化结构，因此 log_time 总是走 now_ns()。publish_time 取 rmw 的
            ///          source_timestamp，即发布端写入时间，不是消息里的 header.stamp；为 0 时
            ///          留空，由核心按 PerMessage 策略回填并标记。sequence 固定 0：适配层不使用
            ///          rmw 的 publication_sequence_number；source_clock 为空，不携带设备时钟
            ///          证据。
            void on_message(
                std::size_t                                       index,
                const std::shared_ptr<rclcpp::SerializedMessage>& message,
                const rclcpp::MessageInfo&                        info
            ) {
                if (!sink_ || index >= topics_.size()) {
                    return;
                }
                auto&               state    = topics_[index];
                const auto&         rmw_info = info.get_rmw_message_info();
                const std::uint64_t log_time =
                    rmw_info.received_timestamp > 0
                        ? static_cast<std::uint64_t>(rmw_info.received_timestamp)
                        : now_ns();
                std::optional<std::uint64_t> publish_time;
                if (rmw_info.source_timestamp > 0) {
                    publish_time = static_cast<std::uint64_t>(rmw_info.source_timestamp);
                }
                const auto&                   serialized = message->get_rcl_serialized_message();
                const robot_mcap::MessageView view{
                    log_time,
                    publish_time,
                    reinterpret_cast<const std::byte*>(serialized.buffer),
                    serialized.buffer_length,
                    0,
                    std::nullopt
                };
                /// @note 只有提交成功才计入 received。QueueFull 每个 topic 只报一次；其余错误
                ///       （Stopped、WriterFailed、InvalidArgument）不在这里诊断，核心会把前两者
                ///       计入清单的 rejected 统计。单条消息的失败结果被丢弃。
                const auto result = sink_->submit_copy(state.channel, view);
                if (result.ok()) {
                    stats_->received(state.option.topic);
                } else if (
                    result.error == robot_mcap::SubmitError::QueueFull && !state.queue_full_reported
                ) {
                    diagnostics_->add(
                        {"ros2_queue_full",
                         "warning",
                         state.option.topic,
                         log_time,
                         "recording queue rejected a message",
                         "drop_message"}
                    );
                    state.queue_full_reported = true;
                }
            }

            /// @brief 幂等，on_stop 和 cleanup() 都会调用。
            /// @details 先置 stopping_ 让 discover() 退出，再取消定时器和 executor；cancel() 只
            ///          唤醒 spin()，不等待在途回调。
            void stop_executor() {
                stopping_.store(true);
                if (discovery_timer_) {
                    discovery_timer_->cancel();
                }
                if (executor_) {
                    executor_->cancel();
                }
            }

            /// @brief 必须在释放订阅和节点之前调用。
            /// @details runtime 的 wait 阶段保证它在 flow 停止 Recorder 之前完成，因此回调不会
            ///          在核心停写之后继续提交消息。
            void join_executor() {
                if (executor_thread_.joinable()) {
                    executor_thread_.join();
                }
            }

            /// @brief release 阶段：先停再 join，然后按依赖逆序释放订阅、定时器、executor 和
            ///        节点。
            /// @note 此时 sink 仍由宿主持有，但 executor 已停止，不会再提交。
            void cleanup() {
                stop_executor();
                join_executor();
                for (auto& state : topics_) {
                    state.subscription.reset();
                }
                discovery_timer_.reset();
                executor_.reset();
                node_.reset();
            }

            std::shared_ptr<IRos2SourceConfig>                   config_;
            std::shared_ptr<IRos2Diagnostics>                    diagnostics_;
            std::shared_ptr<IRos2SourceStats>                    stats_;
            std::shared_ptr<robot_mcap::IMessageSink>            sink_;
            std::shared_ptr<robot_mcap::IRecordingStatus>        status_;
            rclcpp::Node::SharedPtr                              node_;
            rclcpp::executors::SingleThreadedExecutor::SharedPtr executor_;
            rclcpp::TimerBase::SharedPtr                         discovery_timer_;
            std::vector<TopicState>                              topics_;
            std::thread                                          executor_thread_;
            /// @note 宿主线程写、executor 线程读，用 atomic 避免数据竞争。
            std::atomic<bool> stopping_{false};
        };

        /// @brief 运行预检，转发给插件的 precheck()。
        /// @details StartContext 只含输出目录和空间要求，ROS 预检不使用；目录一致性由
        ///          RecordingFlow::attach_sink 校验。
        PrecheckResult Ros2Precheck::run(const StartContext&) {
            return plugin_->precheck();
        }

    }  // namespace

    /// @brief 模块内工厂。
    /// @details 对象必须由本模块创建，再由下面的 destroy 在同一模块内 delete，否则模块卸载后
    ///          析构代码可能已不可用。
    /// @return 新建的插件对象。
    std::unique_ptr<robot_mcap::IPlugin> make_ros2_source_plugin() {
        return std::make_unique<Ros2SourcePlugin>();
    }

}  // namespace robot_mcap::ros2

/// @brief 原生模块 ABI v1 入口，符号名必须与 kPluginModuleEntryPoint 一致。
/// @note module 为静态存储：runtime 只保存指针，在模块卸载前一直使用。
extern "C" {
#ifdef _WIN32
__declspec(dllexport)
#else
__attribute__((visibility("default")))
#endif
const robot_mcap::RobotMcapPluginModuleV1* robot_mcap_plugin_module_v1() {
    static const robot_mcap::RobotMcapPluginModuleV1 module{
        robot_mcap::kPluginModuleAbiVersion,
        "ros2_source",
        []() -> robot_mcap::IPlugin* {
            return robot_mcap::ros2::make_ros2_source_plugin().release();
        },
        [](robot_mcap::IPlugin* plugin) { delete plugin; },
    };
    return &module;
}
}
