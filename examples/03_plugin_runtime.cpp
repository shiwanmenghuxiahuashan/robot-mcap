/// @file
/// @brief 第 3 层：用 PluginRuntime 把 Recorder、RecordingFlow 和一个数据源插件装起来。
/// @details 本示例的数据源按约定只声明 IMessageSink 和 IRecordingStatus。运行时不做权限隔离，
///          宿主绑定的 sink 对象仍可下转型到 IRecordingSink；不要把插件当安全边界。这里的
///          数据源是示例自带的，只依赖公共头，和 tests/support/mock_source.hpp 无关。

#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <system_error>

#include "robot_mcap/plugin_runtime.hpp"
#include "robot_mcap/recorder.hpp"
#include "robot_mcap/recording_flow.hpp"

namespace {

    /// @brief 最小数据源插件。
    /// @details apply() 取服务，activate() 注册通道并提交消息。真实插件会在 activate() 里启动
    ///          订阅或采集线程，这里同步提交 4 条就够看清顺序。
    class SourcePlugin final : public robot_mcap::IPlugin {
       public:
        robot_mcap::PluginDescriptor describe() const override {
            robot_mcap::PluginDescriptor descriptor;
            descriptor.id = "source";
            /// @note 依赖 IRecordingStatus 是排序约束：运行时必须先激活 RecordingFlow，核心
            ///       开始录制后，本插件才会被激活。
            descriptor.
                requires
            = {
                robot_mcap::require_service<robot_mcap::IMessageSink>("IMessageSink"),
                robot_mcap::require_service<robot_mcap::IRecordingStatus>("IRecordingStatus"),
            };
            return descriptor;
        }

        void apply(robot_mcap::Context& context, robot_mcap::Scope&) override {
            /// @note apply 只抓服务。通道注册留到 activate，因为那时核心才保证已经启动。
            sink_   = context.require<robot_mcap::IMessageSink>();
            status_ = context.require<robot_mcap::IRecordingStatus>();
            std::cout << "source apply: services bound\n";
        }

        robot_mcap::Status activate() override {
            if (!status_->recording()) {
                return {"source_activate", {}, "recording flow did not start"};
            }
            robot_mcap::ChannelSpec channel_spec;
            channel_spec.topic            = "/example/telemetry";
            channel_spec.message_encoding = "json";
            /// @note LogTimeOnly 要求每条消息都不带 publish time，由写入器回填 log_time。
            channel_spec.publish_time_policy    = robot_mcap::PublishTimePolicy::LogTimeOnly;
            const robot_mcap::Status registered = sink_->register_channel(channel_spec, channel_);
            if (!registered.ok()) {
                return registered;
            }
            for (std::uint32_t index = 0; index < 4; ++index) {
                const std::string payload = R"({"value":)" + std::to_string(index) + "}";
                const robot_mcap::MessageView view{
                    1'000'000'000 + index * 1'000'000ULL,
                    std::nullopt,
                    reinterpret_cast<const std::byte*>(payload.data()),
                    payload.size(),
                    index,
                    std::nullopt
                };
                const robot_mcap::SubmitResult submitted = sink_->submit_copy(channel_, view);
                if (!submitted.ok()) {
                    return submitted.status;
                }
            }
            std::cout << "source activate: channel " << channel_ << ", submitted 4 messages\n";
            return {};
        }

       private:
        std::shared_ptr<robot_mcap::IMessageSink>     sink_;
        std::shared_ptr<robot_mcap::IRecordingStatus> status_;
        robot_mcap::ChannelId                         channel_ = 0;
    };

    void check(const robot_mcap::Status& status) {
        if (!status.ok()) {
            throw std::runtime_error(
                status.operation + " " + status.path.string() + ": " + status.detail
            );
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

    /// @note 示例不做 JSON 解析，按行挑出清单字段。生产读取器应使用 JSON 库并按
    ///       docs/contracts/session-v1.md 校验。
    void print_manifest_fields(const std::filesystem::path& manifest_path) {
        std::ifstream manifest(manifest_path);
        if (!manifest) {
            throw std::runtime_error("cannot open " + manifest_path.string());
        }
        std::cout << "manifest fields:\n";
        std::string line;
        while (std::getline(manifest, line)) {
            /// @note 顶层字段缩进两格。再挑出统计和通道里的关键行，避免打印整份清单。
            const bool top_level = line.rfind("  \"", 0) == 0 && line.rfind("    \"", 0) != 0;
            if (top_level || line.find("\"topic\"") != std::string::npos ||
                line.find("\"accepted\"") != std::string::npos ||
                line.find("\"rejected\"") != std::string::npos ||
                line.find("\"finalized_messages\"") != std::string::npos) {
                std::cout << "  " << line << '\n';
            }
        }
    }

}  // namespace

/// @brief 程序入口。
/// @param argc 参数个数。
/// @param argv 参数数组。
/// @return 进程退出码。
int main(int argc, char** argv) {
    try {
        const std::filesystem::path root =
            argc > 1 ? std::filesystem::path(argv[1]) : std::filesystem::path(".");
        const std::filesystem::path parent = root / "03-plugin";

        /// @note start() 不接受已存在的会话目录，重复运行前先清掉上一次的结果。
        std::error_code ignored;
        std::filesystem::remove_all(parent / "session", ignored);
        std::filesystem::create_directories(parent);

        /// @note 装配链：Recorder -> CoreRecordingSink -> RecordingFlow -> PluginRuntime。
        ///       sink 与宿主共享 Recorder 的所有权，flow 负责预检和核心启停。
        robot_mcap::RecorderOptions recorder_options;
        recorder_options.parent_directory = parent;
        recorder_options.session_id       = "session";
        auto recorder = std::make_shared<robot_mcap::Recorder>(recorder_options);
        auto sink     = std::make_shared<robot_mcap::CoreRecordingSink>(recorder);
        auto flow =
            std::make_shared<robot_mcap::RecordingFlow>(robot_mcap::StartContext{parent, 0});

        robot_mcap::PluginRuntime runtime;
        /// @note 宿主服务、内置 flow 工厂和示例工厂都必须在 start() 之前注册。
        check(runtime.bind_host_service<robot_mcap::IRecordingSink>(sink, "IRecordingSink"));
        check(
            runtime.add_plugin_factory("recording_flow", robot_mcap::recording_flow_factory(flow))
        );
        check(runtime.add_plugin_factory("source", []() -> std::shared_ptr<robot_mcap::IPlugin> {
            return std::make_shared<SourcePlugin>();
        }));

        /// @note 参数顺序故意把 source 写在 flow 前面。运行时按依赖排序，source 依赖 flow
        ///       提供的 IMessageSink 和 IRecordingStatus，所以 flow 一定先 apply 和 activate。
        check(runtime.start({"source", "recording_flow"}));
        std::cout << "runtime running, flow recording=" << (flow->recording() ? "true" : "false")
                  << '\n';

        const robot_mcap::RuntimeStopResult stopped = runtime.stop();
        check_stop(stopped);
        std::cout << "runtime stopped\n";
        if (!flow->result().stop.has_value() || !flow->result().stop->ok()) {
            throw std::runtime_error("recording flow did not stop cleanly");
        }

        const std::filesystem::path session = parent / "session";
        print_manifest_fields(session / "manifest.json");
        std::cout << "session: " << session.string() << '\n';
        return 0;
    } catch (const std::exception& error) {
        std::cerr << "03_plugin_runtime failed: " << error.what() << '\n';
        return 1;
    }
}
