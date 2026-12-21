/// @file
/// @brief 第 1 层：不走插件运行时，直接用 Recorder 写一个会话。
/// @details 目的是看清核心 API 只有五个动作：start、register_channel、submit_copy 或
///          submit_owned、stop。02_read_session 会读回这里写出的数据。

#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <iostream>
#include <optional>
#include <string>
#include <system_error>

#include "robot_mcap/recorder.hpp"

namespace {

    const char* name_of(robot_mcap::FileState state) {
        switch (state) {
            case robot_mcap::FileState::Unknown:
                return "unknown";
            case robot_mcap::FileState::Partial:
                return "partial";
            case robot_mcap::FileState::Finalized:
                return "finalized";
        }
        return "?";
    }

    const char* name_of(robot_mcap::DurabilityState state) {
        switch (state) {
            case robot_mcap::DurabilityState::NotRequested:
                return "not_requested";
            case robot_mcap::DurabilityState::Confirmed:
                return "confirmed";
            case robot_mcap::DurabilityState::Failed:
                return "failed";
        }
        return "?";
    }

    const char* name_of(robot_mcap::StopReason reason) {
        switch (reason) {
            case robot_mcap::StopReason::Requested:
                return "requested";
            case robot_mcap::StopReason::WriterFailure:
                return "writer_failure";
            case robot_mcap::StopReason::TimingFailure:
                return "timing_failure";
            case robot_mcap::StopReason::PublishFailure:
                return "publish_failure";
            case robot_mcap::StopReason::StartFailure:
                return "start_failure";
            case robot_mcap::StopReason::NotStarted:
                return "not_started";
        }
        return "?";
    }

    int print_error(const robot_mcap::Status& status) {
        std::cerr << status.operation;
        if (!status.path.empty()) {
            std::cerr << " " << status.path.string();
        }
        std::cerr << ": " << status.detail << '\n';
        return 1;
    }

}  // namespace

/// @brief 程序入口。
/// @param argc 参数个数。
/// @param argv 参数数组。
/// @return 进程退出码。
int main(int argc, char** argv) {
    namespace fs        = std::filesystem;
    const fs::path root = argc > 1 ? fs::path(argv[1]) : fs::path(".");

    const fs::path parent = root / "01-core";

    /// @note 独占创建会话目录，同名的旧目录会让它失败。示例直接删掉上一次的结果，这样重复
    ///       运行不需要手动清理。

    std::error_code ignored;

    fs::remove_all(parent / "session", ignored);

    /// @note 示例自己打印失败原因，不用会抛异常的 create_directories 重载。
    std::error_code create_error;

    fs::create_directories(parent, create_error);

    if (create_error) {
        std::cerr << "cannot create " << parent.string() << ": " << create_error.message() << '\n';
        return 1;
    }

    robot_mcap::RecorderOptions options;
    options.parent_directory = parent;
    options.session_id       = "session";
    /// @note 队列预算远大于 5 条小消息，这里不会触发 QueueFull。
    options.queue_byte_limit = 1ULL * 1024 * 1024;

    robot_mcap::Recorder recorder(options);
    if (const auto started = recorder.start(); !started.ok()) {
        return print_error(started);
    }

    /// @note 通道描述是落盘契约的一部分。PerMessage 允许每条消息携带真实 publish time，也
    ///       允许缺省后回填；这里每条都提供，02 读回时可以直接看到。
    robot_mcap::ChannelSpec channel_spec;
    channel_spec.topic            = "/demo/telemetry";
    channel_spec.message_encoding = "json";
    channel_spec.schema           = robot_mcap::SchemaSpec{
        "DemoTelemetry",
        "jsonschema",
        R"({"type":"object","properties":{"value":{"type":"integer"}}})"
    };
    channel_spec.publish_time_policy = robot_mcap::PublishTimePolicy::PerMessage;

    robot_mcap::ChannelId channel = 0;
    if (const auto registered = recorder.register_channel(channel_spec, channel);
        !registered.ok()) {
        return print_error(registered);
    }
    std::cout << "registered channel " << channel << ": " << channel_spec.topic << '\n';

    /// @note submit_copy：view 只在这次调用期间有效，Recorder 在返回前复制载荷。
    for (std::uint32_t index = 0; index < 3; ++index) {
        /// @note 载荷必须是上面 schema 声明的 JSON，Foxglove 才能解析成字段。
        const std::string             payload  = "{\"value\":" + std::to_string(index) + "}";
        const std::uint64_t           log_time = 1'000'000'000 + index * 1'000'000ULL;
        const robot_mcap::MessageView view{
            log_time,
            log_time + 7,
            reinterpret_cast<const std::byte*>(payload.data()),
            payload.size(),
            index,
            std::nullopt
        };
        const robot_mcap::SubmitResult submitted = recorder.submit_copy(channel, view);
        if (!submitted.ok()) {
            return print_error(submitted.status);
        }
        std::cout << "submit_copy sequence=" << index << " bytes=" << payload.size() << '\n';
    }

    /// @note submit_owned：成功时 data 的所有权转移给录制器，失败时调用方的 buffer 不变。
    for (std::uint32_t index = 3; index < 5; ++index) {
        const std::string        payload  = "{\"value\":" + std::to_string(index) + "}";
        const std::uint64_t      log_time = 1'000'000'000 + index * 1'000'000ULL;
        robot_mcap::OwnedMessage message;
        message.log_time_ns     = log_time;
        message.publish_time_ns = log_time + 7;
        message.sequence        = index;
        message.data.assign(
            reinterpret_cast<const std::byte*>(payload.data()),
            reinterpret_cast<const std::byte*>(payload.data()) + payload.size()
        );
        const robot_mcap::SubmitResult submitted =
            recorder.submit_owned(channel, std::move(message));
        if (!submitted.ok()) {
            return print_error(submitted.status);
        }
        std::cout << "submit_owned sequence=" << index << " bytes=" << payload.size() << '\n';
    }

    /// @note stop() 停止接收、排空队列、完成 MCAP 并发布清单，然后返回最终状态。
    const robot_mcap::StopResult stopped = recorder.stop();
    std::cout << "stop: file_state=" << name_of(stopped.file_state)
              << " durability=" << name_of(stopped.durability_state)
              << " reason=" << name_of(stopped.reason)
              << " ok=" << (stopped.ok() ? "true" : "false") << '\n';
    if (!stopped.ok()) {
        return print_error(stopped.error);
    }
    if (stopped.file_state != robot_mcap::FileState::Finalized) {
        std::cerr << "expected a finalized data file\n";
        return 1;
    }

    const fs::path session = recorder.parent_directory() / options.session_id;
    std::cout << "session: " << session.string() << '\n';
    return 0;
}
