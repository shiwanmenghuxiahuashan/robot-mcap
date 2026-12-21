/// @file
/// @brief 不依赖 ROS 的端到端录制/重放测试，由 CTest 目标 record_replay 调用。
/// @details 直接使用 Recorder 和 PluginRuntime 两条路径，产生五个会话：
///          direct-copy/direct-owned 分别走 submit_copy/submit_owned 录制，再各自重放成
///          replay-copy/replay-owned；runtime 用 MockSourcePlugin 验证宿主装配路径。断言只看
///          用户可观察的产物：MCAP 读回内容、会话文件、manifest 冒烟字段和 StopResult，不碰
///          内部计数器或线程细节。

#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <iterator>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "robot_mcap/plugin_runtime.hpp"
#include "robot_mcap/recorder.hpp"
#include "robot_mcap/recording_flow.hpp"
#include "support/mock_source.hpp"
#include "support/session_reader.hpp"

namespace {

    using robot_mcap_test::RecordedMessage;

    /// @brief 测试规模与时间/序号公式常量。
    /// @details 直接路径录 4096 条 256 字节消息，消息量足以暴露顺序、编号或截断错误；runtime
    ///          路径显式设置 2048 条 128 字节消息，不依赖 MockSourcePlugin 默认值。两组共用
    ///          同一套时间/序号规则：log time 每条加 1 ms，publish time 再加 7 ns，wire
    ///          sequence = 7 + index * 3。数值刻意非零、非连续，字段互换或重新编号都会在比对时
    ///          失败。
    constexpr std::uint32_t kDirectMessages      = 4096;
    constexpr std::size_t   kDirectPayloadBytes  = 256;
    constexpr std::uint32_t kRuntimeMessages     = 2048;
    constexpr std::size_t   kRuntimePayloadBytes = 128;
    constexpr std::uint64_t kStartLogTimeNs      = 1'000'000'000;
    constexpr std::uint64_t kLogTimeStepNs       = 1'000'000;
    constexpr std::uint64_t kPublishTimeOffsetNs = 7;
    constexpr std::uint32_t kSequenceStride      = 3;
    constexpr std::uint32_t kSequenceOffset      = 7;
    /// @note 队列预算大于单个场景的总载荷，避免 QueueFull 把数据路径测试变成拒绝路径。
    constexpr std::uint64_t kQueueByteLimit = 8ULL * 1024 * 1024;

/// @note 没有测试框架：失败抛 runtime_error，main 捕获后非零退出。CHECK_OK 和 CHECK_SUBMIT
///       把 Status 的 operation、path、detail 拼进消息，便于定位。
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

    void check_submit(const robot_mcap::SubmitResult& result) {
        if (!result.ok()) {
            throw std::runtime_error(
                result.status.operation + " " + result.status.path.string() + ": " +
                result.status.detail
            );
        }
    }

/// @brief 断言 SubmitResult 成功。
#define CHECK_SUBMIT(expression) check_submit(expression)

    /// @brief 期望载荷公式。
    /// @details 期望值与 mock 源分开实现。两份公式出现分歧时，测试会失败，而不是自己证明自己。
    ///          这里按 wire sequence 的小端前 4 字节和 0xA5 填充重建；不能调用 mock_payload，
    ///          否则 mock 的错误会和期望一起漂移。
    std::vector<std::byte> expected_payload(std::uint32_t sequence, std::size_t size) {
        std::vector<std::byte> payload(size < 4 ? 4 : size, std::byte{0xA5});
        for (std::size_t index = 0; index < 4; ++index) {
            payload[index] = static_cast<std::byte>((sequence >> (8 * index)) & 0xFFU);
        }
        return payload;
    }

    /// @brief 时间与序号的期望公式，和 mock_source.hpp 独立维护。
    /// @details 参数 index 是录制序号，不是 wire sequence；wire 值由 expected_wire_sequence
    ///          单独推导。
    std::uint64_t expected_log_time(std::uint32_t index) {
        return kStartLogTimeNs + static_cast<std::uint64_t>(index) * kLogTimeStepNs;
    }

    std::uint64_t expected_publish_time(std::uint32_t index) {
        return expected_log_time(index) + kPublishTimeOffsetNs;
    }

    std::uint32_t expected_wire_sequence(std::uint32_t index) {
        return kSequenceOffset + index * kSequenceStride;
    }

    /// @brief schema 描述在测试侧独立构造，不复用 mock 支持件里的值。
    /// @details schema 名、编码和字段文本一旦任一侧被改，读回比对就会失败。payload 不是合法
    ///          CDR，但核心只搬运字节、不解析；真实 CDR 合法性由 ros2_jazzy 测试覆盖。
    robot_mcap::SchemaSpec mock_schema() {
        return {"robot_mcap_test/MockTelemetry", "ros2msg", "uint32 sequence\nuint8[] payload\n"};
    }

    /// @brief 直接录制路径的通道描述。
    /// @details topic 和 encoding 与 MockSourceConfig 的默认值一致，改任一侧都要同步，否则
    ///          runtime 场景会在比对时失败。PerMessage 让每条都带真实 publish time，覆盖完整
    ///          时间路径。
    robot_mcap::ChannelSpec mock_channel() {
        return {"/mock/telemetry", "cdr", mock_schema(), robot_mcap::PublishTimePolicy::PerMessage};
    }

    /// @brief 按录制序号 index 重建全部期望值并逐字段比对。
    /// @details 参数 sequence 是 index，不是 wire sequence；wire 值由 expected_wire_sequence
    ///          推导，命名容易混淆。比对按文件物理顺序，与提交顺序一致，所以顺序变化也会被发现。
    void check_message(
        const RecordedMessage& message,
        std::uint32_t          sequence,
        std::size_t            payload_size
    ) {
        const auto schema = mock_schema();
        CHECK(message.topic == "/mock/telemetry");
        CHECK(message.encoding == "cdr");
        CHECK(message.schema_name == schema.name);
        CHECK(message.schema_encoding == schema.encoding);
        CHECK(message.schema_data == schema.data);
        const std::uint32_t wire_sequence = expected_wire_sequence(sequence);
        CHECK(message.log_time == expected_log_time(sequence));
        CHECK(message.publish_time == expected_publish_time(sequence));
        CHECK(message.sequence == wire_sequence);
        CHECK(message.data == expected_payload(wire_sequence, payload_size));
    }

    std::string read_text(const std::filesystem::path& path) {
        std::ifstream input(path, std::ios::binary);
        if (!input) {
            throw std::runtime_error("cannot read " + path.string());
        }
        return std::string(std::istreambuf_iterator<char>(input), std::istreambuf_iterator<char>());
    }

    /// @brief manifest 冒烟检查。
    /// @details manifest 的完整解析由 recorder_lifecycle 覆盖。这里在集成层做冒烟检查，防止
    ///          零字节或丢失关键字段的清单被当成可用会话。用子串匹配而不是 JSON 解析，避免给
    ///          核心测试引入 JSON 依赖；因此这里只锁定终态、计数、topic/schema 名和
    ///          publish_time_policy 是否出现。
    void check_manifest(const std::filesystem::path& session, std::uint64_t messages) {
        const auto manifest = read_text(session / "manifest.json");
        CHECK(manifest.find("\"state\": \"finalized\"") != std::string::npos);
        CHECK(manifest.find("\"message_count\": " + std::to_string(messages)) != std::string::npos);
        CHECK(manifest.find("\"accepted\": " + std::to_string(messages)) != std::string::npos);
        CHECK(manifest.find("\"topic\": \"/mock/telemetry\"") != std::string::npos);
        CHECK(manifest.find("\"name\": \"robot_mcap_test/MockTelemetry\"") != std::string::npos);
        CHECK(manifest.find("\"publish_time_policy\": \"per_message\"") != std::string::npos);
        CHECK(std::filesystem::file_size(session / "recording-config.json") > 0);
    }

    /// @brief 比对两个会话的读回消息。
    /// @details 两个会话必须逐条、逐字段相同，顺序也相同（按文件物理顺序读取）。任一处不同说明
    ///          读回或重放路径丢了字段、改了序号或改了载荷。
    void check_same_stream(
        const std::vector<RecordedMessage>& first,
        const std::vector<RecordedMessage>& second
    ) {
        CHECK(first.size() == second.size());
        for (std::size_t index = 0; index < first.size(); ++index) {
            CHECK(first[index].topic == second[index].topic);
            CHECK(first[index].encoding == second[index].encoding);
            CHECK(first[index].schema_name == second[index].schema_name);
            CHECK(first[index].schema_encoding == second[index].schema_encoding);
            CHECK(first[index].schema_data == second[index].schema_data);
            CHECK(first[index].log_time == second[index].log_time);
            CHECK(first[index].publish_time == second[index].publish_time);
            CHECK(first[index].sequence == second[index].sequence);
            CHECK(first[index].data == second[index].data);
        }
    }

    /// @brief 直接录制一个会话。
    /// @details 直接使用 Recorder，不经过 PluginRuntime。owned 选择 submit_owned 或
    ///          submit_copy；其余流程相同：录 4096 条带 Schema 的消息，停止后检查终态、会话
    ///          产物、manifest 冒烟字段，再用上游 reader 逐条比对。返回会话目录，供重放用例作为
    ///          输入。
    /// @param root 测试根目录。
    /// @param owned 是否走 submit_owned。
    /// @param name 场景子目录名。
    /// @return 会话目录。
    std::filesystem::path
    record_direct(const std::filesystem::path& root, bool owned, const std::string& name) {
        const auto parent = root / name;
        std::filesystem::create_directories(parent);
        robot_mcap::RecorderOptions options;
        options.parent_directory = parent;
        options.session_id       = "session";
        options.queue_byte_limit = kQueueByteLimit;
        robot_mcap::Recorder recorder(options);
        CHECK_OK(recorder.start());
        robot_mcap::ChannelId channel = 0;
        CHECK_OK(recorder.register_channel(mock_channel(), channel));
        for (std::uint32_t index = 0; index < kDirectMessages; ++index) {
            const std::uint32_t sequence     = expected_wire_sequence(index);
            auto                payload      = expected_payload(sequence, kDirectPayloadBytes);
            const std::uint64_t log_time     = expected_log_time(index);
            const std::uint64_t publish_time = expected_publish_time(index);
            if (owned) {
                robot_mcap::OwnedMessage message;
                message.log_time_ns     = log_time;
                message.publish_time_ns = publish_time;
                message.sequence        = sequence;
                message.data            = std::move(payload);
                CHECK_SUBMIT(recorder.submit_owned(channel, std::move(message)));
            } else {
                const robot_mcap::MessageView view{
                    log_time,
                    publish_time,
                    payload.data(),
                    payload.size(),
                    sequence,
                    std::nullopt
                };
                CHECK_SUBMIT(recorder.submit_copy(channel, view));
            }
        }
        const robot_mcap::StopResult stopped = recorder.stop();
        CHECK(stopped.ok());
        CHECK(stopped.file_state == robot_mcap::FileState::Finalized);
        /// @note file_state 不是 Finalized 时，后面的读回结果都不可信。
        const auto session = parent / "session";
        /// @note 三个文件是 v1 完成会话的最小集合；timing 旁路只在有额外时间证据时出现，
        ///       本测试的时间都由调用方直接给出，不要求旁路文件。
        CHECK(std::filesystem::exists(session / "data_0000.mcap"));
        CHECK(std::filesystem::exists(session / "recording-config.json"));
        CHECK(std::filesystem::exists(session / "manifest.json"));
        check_manifest(session, kDirectMessages);
        const auto messages = robot_mcap_test::read_messages(session / "data_0000.mcap");
        CHECK(messages.size() == kDirectMessages);
        for (std::uint32_t sequence = 0; sequence < kDirectMessages; ++sequence) {
            check_message(messages[sequence], sequence, kDirectPayloadBytes);
        }
        return session;
    }

    /// @brief 把第一个会话读回后原样重放进第二个 Recorder，再读回并逐字段比较。
    /// @details 重放使用 submit_owned，通道按读回的 schema 元数据重新注册；这验证数据契约在
    ///          “读 -> 写”第二遍后仍然成立，也验证用读回描述在新 Recorder 中注册通道不会改变
    ///          任何字段。通道策略用 PerMessage，因为读回记录都带 publish time。
    void replay_session(
        const std::filesystem::path& first_session,
        const std::filesystem::path& replay_parent
    ) {
        const auto messages = robot_mcap_test::read_messages(first_session / "data_0000.mcap");
        CHECK(!messages.empty());
        std::filesystem::create_directories(replay_parent);
        robot_mcap::RecorderOptions options;
        options.parent_directory = replay_parent;
        options.session_id       = "replay";
        options.queue_byte_limit = kQueueByteLimit;
        robot_mcap::Recorder recorder(options);
        CHECK_OK(recorder.start());
        const robot_mcap::ChannelSpec channel_spec{
            messages.front().topic,
            messages.front().encoding,
            robot_mcap::SchemaSpec{
                messages.front().schema_name,
                messages.front().schema_encoding,
                messages.front().schema_data
            },
            robot_mcap::PublishTimePolicy::PerMessage
        };
        robot_mcap::ChannelId channel = 0;
        CHECK_OK(recorder.register_channel(channel_spec, channel));
        /// @note 本测试录制的每条消息都有 publish time，所以读回值可以直接用于重放；若某条是
        ///       回填值，这里会把 log_time 当成源时间写回去，掩盖时间证据丢失。
        for (const auto& message : messages) {
            robot_mcap::OwnedMessage owned;
            owned.log_time_ns     = message.log_time;
            owned.publish_time_ns = message.publish_time;
            owned.sequence        = message.sequence;
            owned.data            = message.data;
            CHECK_SUBMIT(recorder.submit_owned(channel, std::move(owned)));
        }
        const robot_mcap::StopResult stopped = recorder.stop();
        CHECK(stopped.ok());
        CHECK(stopped.file_state == robot_mcap::FileState::Finalized);
        const auto replayed =
            robot_mcap_test::read_messages(replay_parent / "replay" / "data_0000.mcap");
        check_same_stream(messages, replayed);
    }

    /// @brief 宿主装配路径：Recorder -> CoreRecordingSink -> RecordingFlow -> PluginRuntime。
    /// @details 数据源是只依赖公共接口的 MockSourcePlugin。这里不直接调用 Recorder 的写 API，
    ///          验证 runtime.start/stop 的依赖排序、预检和收尾能把数据完整落盘。
    void record_with_runtime(const std::filesystem::path& root) {
        const auto parent = root / "runtime";
        std::filesystem::create_directories(parent);
        robot_mcap::RecorderOptions options;
        options.parent_directory = parent;
        options.session_id       = "runtime";
        options.queue_byte_limit = kQueueByteLimit;
        auto recorder            = std::make_shared<robot_mcap::Recorder>(options);
        auto sink                = std::make_shared<robot_mcap::CoreRecordingSink>(recorder);
        auto flow =
            std::make_shared<robot_mcap::RecordingFlow>(robot_mcap::StartContext{parent, 0});
        robot_mcap_test::MockSourceConfig config;
        /// @note message 数、载荷、schema、publish offset 和 sequence 参数都显式写回测试常量，
        ///       避免支持件默认值变动后 runtime 场景悄悄换口径。时间起点/步长、topic 和 encoding
        ///       仍用 MockSourceConfig 默认值，改动默认值时这里必须同步；publish_time_policy
        ///       同样沿用支持件默认值 PerMessage。
        config.message_count          = kRuntimeMessages;
        config.payload_size           = kRuntimePayloadBytes;
        config.schema                 = mock_schema();
        config.publish_time_offset_ns = kPublishTimeOffsetNs;
        config.sequence_stride        = kSequenceStride;
        config.sequence_offset        = kSequenceOffset;
        robot_mcap::PluginRuntime runtime;
        CHECK_OK(runtime.bind_host_service<robot_mcap::IRecordingSink>(sink, "IRecordingSink"));
        CHECK_OK(
            runtime.add_plugin_factory("recording_flow", robot_mcap::recording_flow_factory(flow))
        );
        CHECK_OK(runtime.add_plugin_factory(
            config.plugin_id,
            [config]() -> std::shared_ptr<robot_mcap::IPlugin> {
                return std::make_shared<robot_mcap_test::MockSourcePlugin>(config);
            }
        ));
        /// @note 源依赖 flow 提供的 IMessageSink 和 IRecordingStatus，运行时必须先启动 flow。
        ///       这里故意把源写在参数前面，证明顺序由依赖解析决定，而不是列表顺序。
        CHECK_OK(runtime.start({config.plugin_id, "recording_flow"}));
        CHECK(flow->recording());
        const robot_mcap::RuntimeStopResult stopped = runtime.stop();
        CHECK(stopped.ok());
        /// @note flow 的 stop 结果必须存在且 ok，说明关闭阶段走完了核心收尾。
        CHECK(flow->result().stop.has_value());
        CHECK(flow->result().stop->ok());
        const auto messages = robot_mcap_test::read_messages(parent / "runtime" / "data_0000.mcap");
        check_manifest(parent / "runtime", kRuntimeMessages);
        CHECK(messages.size() == kRuntimeMessages);
        for (std::uint32_t sequence = 0; sequence < kRuntimeMessages; ++sequence) {
            check_message(messages[sequence], sequence, kRuntimePayloadBytes);
        }
    }

}  // namespace

/// @brief 测试入口。
/// @param argc 参数个数。
/// @param argv 参数数组。
/// @return 成功返回 0，失败返回 1。
int main(int argc, char** argv) {
    try {
        if (argc != 2) {
            std::cerr << "expected a test output directory\n";
            return 1;
        }
        const std::filesystem::path test_root = std::filesystem::path(argv[1]) / "record_replay";
        /// @note 每次从空目录开始，避免上次失败留下的会话干扰本次断言。
        std::filesystem::remove_all(test_root);
        std::filesystem::create_directories(test_root);
        /// @note 五个会话：direct-copy、direct-owned、replay-copy、replay-owned、runtime。
        ///       replay-copy 使用 direct-copy 的输出，replay-owned 使用 direct-owned 的输出；
        ///       调换会让重放验证的路径和名字不符。
        const auto copy_session  = record_direct(test_root, false, "direct-copy");
        const auto owned_session = record_direct(test_root, true, "direct-owned");
        replay_session(copy_session, test_root / "replay-copy");
        replay_session(owned_session, test_root / "replay-owned");
        record_with_runtime(test_root);
        std::cout << "record_replay: ok\n";
        return 0;
    } catch (const std::exception& error) {
        std::cerr << "record_replay failed: " << error.what() << '\n';
        return 1;
    }
}
