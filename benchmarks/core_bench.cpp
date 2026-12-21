/// @file
/// @brief 核心录制 benchmark：直接驱动 Recorder、RecordingFlow 和上游 reader，逐场景输出
///        一行 CSV。
/// @details 只在 ROBOT_MCAP_BUILD_BENCHMARKS 时构建，由 benchmarks/README.md 的流程手动运行，
///          不参与测试。单次进程只产出一份测量，日常运行只证明功能正确（读回不符会抛异常）；
///          性能基线要求同一机器、Release 构建、每场景跑 5 次取中位数和 min/max。数字只在同一
///          环境内做回归比较，跨机器或跨文件系统不可比。
#include <algorithm>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <iomanip>
#include <iostream>
#include <memory>
#include <optional>
#include <sstream>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "robot_mcap/plugin_runtime.hpp"
#include "robot_mcap/recorder.hpp"
#include "robot_mcap/recording_flow.hpp"
#include "support/mock_source.hpp"
#include "support/session_reader.hpp"

/// @note build_type 由 CMake 以 $\<CONFIG> 注入，单配置生成器下就是 CMAKE_BUILD_TYPE。
///       输出头里的 build_type 不是 Release 时，这一轮数字不进基线（README 口径）。
#ifndef ROBOT_MCAP_BENCH_BUILD_TYPE
#define ROBOT_MCAP_BENCH_BUILD_TYPE "unknown"
#endif

/// @brief 编译器标识串，写入 CSV 头部。
#if defined(__VERSION__)
#define ROBOT_MCAP_BENCH_COMPILER __VERSION__
#elif defined(_MSC_VER)
#define ROBOT_MCAP_BENCH_COMPILER "MSVC"
#else
#define ROBOT_MCAP_BENCH_COMPILER "unknown"
#endif

namespace {

    using Clock = std::chrono::steady_clock;
    using MiB   = std::uint64_t;

    constexpr std::uint32_t kCopyMessages     = 20000;
    constexpr std::uint32_t kOwnedMessages    = 20000;
    constexpr std::uint32_t kLargeMessages    = 1000;
    constexpr std::uint32_t kRuntimeMessages  = 10000;
    constexpr std::uint32_t kSyncMessages     = 2000;
    constexpr std::uint32_t kOverloadAttempts = 1000;
    constexpr std::size_t   kSmallPayload     = 1024;
    constexpr std::size_t   kLargePayload     = 64 * 1024;
    constexpr std::size_t   kOverloadPayload  = 1024 * 1024;
    constexpr std::uint64_t kMiB              = 1024ULL * 1024ULL;
    /// @brief 队列预算常量。
    /// @details 队列预算是排队中的 payload 字节上限，不含正在写入的那一条（见
    ///          RecorderOptions）。吞吐场景的预算都大于该场景总载荷，保证 submit 一路被接受，
    ///          数字反映吞吐而不是过载拒绝；overload 相反，1 MiB 预算故意小于 1000 × 1 MiB 的
    ///          提交量。改消息数或载荷时要重算这几个预算，否则场景语义会悄悄变成过载测试。
    constexpr std::uint64_t kSmallQueue    = 32 * kMiB;
    constexpr std::uint64_t kLargeQueue    = 80 * kMiB;
    constexpr std::uint64_t kRuntimeQueue  = 16 * kMiB;
    constexpr std::uint64_t kSyncQueue     = 4 * kMiB;
    constexpr std::uint64_t kOverloadQueue = 1 * kMiB;
    /// @note 合成时间轴：从 1 s 起每条 +1 ms，只保证 log_time 有序、可复现。它不模拟真实
    ///       采集节奏，也不参与速率计算；速率只按循环实际耗时算。
    constexpr std::uint64_t kStartLogTimeNs = 1'000'000'000;
    constexpr std::uint64_t kLogTimeStepNs  = 1'000'000;

    /// @brief 一个场景的完整测量。
    /// @details submit_* 只覆盖提交循环，stop_* 只覆盖收尾，e2e 是两段之和；读回校验和文件大小
    ///          在计时之外。
    struct Measurement {
        std::string   scenario;
        std::uint64_t payload_bytes = 0;
        std::uint64_t messages      = 0;
        std::uint64_t queue_bytes   = 0;
        std::uint64_t submit_ns     = 0;
        std::uint64_t stop_ns       = 0;
        std::uint64_t file_bytes    = 0;
        std::uint64_t accepted      = 0;
        std::uint64_t rejected      = 0;
        std::uint64_t read_back     = 0;
        bool          verified      = false;
        /// @note owned 的提交阶段只做队列转移，overload 大多是拒绝，两者的 submit 吞吐都不是
        ///       载荷吞吐；对应列打印 `-` 而不是 0，防止被当成零吞吐参与比较。owned 行看 e2e，
        ///       overload 只看 accepted/rejected 和延迟。
        bool submit_throughput_meaningful = true;
        bool e2e_throughput_meaningful    = true;
        /// @note 逐条提交延迟；runtime 和 replay 场景不填，CSV 的 p50/p95/p99 因此打印 `-`。
        std::vector<std::uint64_t> submit_latency_ns;
    };

    std::uint64_t elapsed_ns(Clock::time_point start, Clock::time_point end) {
        return static_cast<std::uint64_t>(
            std::chrono::duration_cast<std::chrono::nanoseconds>(end - start).count()
        );
    }

    double mib_per_second(std::uint64_t bytes, std::uint64_t ns) {
        if (ns == 0) {
            return 0;
        }
        return static_cast<double>(bytes) / (1024.0 * 1024.0) / (static_cast<double>(ns) / 1e9);
    }

    /// @note 取排序后 floor(fraction * (n - 1)) 处的值，不做插值；样本少时 p99 接近最大值。
    std::uint64_t percentile(std::vector<std::uint64_t> values, double fraction) {
        if (values.empty()) {
            return 0;
        }
        std::sort(values.begin(), values.end());
        const auto index = static_cast<std::size_t>(fraction * (values.size() - 1));
        return values[index];
    }

    std::string fixed(double value) {
        std::ostringstream out;
        out << std::fixed << std::setprecision(2) << value;
        return out.str();
    }

    std::string microseconds_or_dash(const Measurement& measurement, double fraction) {
        if (measurement.submit_latency_ns.empty()) {
            return "-";
        }
        std::ostringstream out;
        out << std::fixed << std::setprecision(2)
            << static_cast<double>(percentile(measurement.submit_latency_ns, fraction)) / 1000.0;
        return out.str();
    }

    void check_ok(const robot_mcap::Status& status) {
        if (!status.ok()) {
            throw std::runtime_error(
                status.operation + " " + status.path.string() + ": " + status.detail
            );
        }
    }

    void check_submit(const robot_mcap::SubmitResult& result) {
        if (!result.ok()) {
            throw std::runtime_error(
                result.status.operation + " " + result.status.path.string() + ": " +
                result.status.detail
            );
        }
    }

    /// @note 所有场景共用一个合成通道。PerMessage 策略且每条都带 publish_time，因此不会写时间
    ///       旁路文件，各场景的写路径开销保持一致。
    robot_mcap::SchemaSpec bench_schema() {
        return {"robot_mcap_test/MockTelemetry", "ros2msg", "uint32 sequence\nuint8[] payload\n"};
    }

    robot_mcap::ChannelSpec bench_channel() {
        return {
            "/bench/telemetry",
            "cdr",
            bench_schema(),
            robot_mcap::PublishTimePolicy::PerMessage
        };
    }

    std::uint64_t bench_log_time(std::uint32_t sequence) {
        return kStartLogTimeNs + static_cast<std::uint64_t>(sequence) * kLogTimeStepNs;
    }

    void print_environment(const std::filesystem::path& root) {
        std::cout << "# build_type=" << ROBOT_MCAP_BENCH_BUILD_TYPE
                  << " compiler=" << ROBOT_MCAP_BENCH_COMPILER
                  << " pointer_bits=" << sizeof(void*) * 8 << '\n';
        std::cout << "# output=" << root.string() << '\n';
    }

    void print_header() {
        std::cout << "scenario,payload_bytes,messages,queue_bytes,submit_ms,msgs_per_s,"
                     "submit_mib_per_s,p50_us,p95_us,p99_us,stop_ms,e2e_mib_per_s,"
                     "file_bytes,accepted,rejected,read_back,verified\n";
    }

    void print_row(const Measurement& measurement) {
        const double        submit_s       = static_cast<double>(measurement.submit_ns) / 1e9;
        const double        messages_per_s = submit_s > 0 ? measurement.messages / submit_s : 0;
        const std::uint64_t payload_bytes  = measurement.messages * measurement.payload_bytes;
        const std::uint64_t total_ns       = measurement.submit_ns + measurement.stop_ns;
        const std::string   messages_text =
            measurement.submit_throughput_meaningful ? fixed(messages_per_s) : "-";
        const std::string submit_mib_text =
            measurement.submit_throughput_meaningful
                ? fixed(mib_per_second(payload_bytes, measurement.submit_ns))
                : "-";
        const std::string e2e_mib_text = measurement.e2e_throughput_meaningful
                                             ? fixed(mib_per_second(payload_bytes, total_ns))
                                             : "-";
        std::cout << measurement.scenario << ',' << measurement.payload_bytes << ','
                  << measurement.messages << ',' << measurement.queue_bytes << ','
                  << fixed(static_cast<double>(measurement.submit_ns) / 1e6) << ',' << messages_text
                  << ',' << submit_mib_text << ',' << microseconds_or_dash(measurement, 0.50) << ','
                  << microseconds_or_dash(measurement, 0.95) << ','
                  << microseconds_or_dash(measurement, 0.99) << ','
                  << fixed(static_cast<double>(measurement.stop_ns) / 1e6) << ',' << e2e_mib_text
                  << ',' << measurement.file_bytes << ',' << measurement.accepted << ','
                  << measurement.rejected << ',' << measurement.read_back << ','
                  << (measurement.verified ? "true" : "false") << '\n';
    }

    /// @brief 直接录制场景。
    /// @details 载荷在计时循环前生成好，所以 submit 列不含载荷分配；读回校验在 stop 之后、所有
    ///          计时之外。sync 场景额外要求 stop 返回已确认的持久化。
    Measurement record_direct(
        const std::filesystem::path& root,
        const std::string&           name,
        std::uint32_t                messages,
        std::size_t                  payload_bytes,
        std::uint64_t                queue_bytes,
        bool                         owned,
        robot_mcap::DurabilityMode   durability
    ) {
        const auto parent = root / name;
        std::filesystem::remove_all(parent);
        std::filesystem::create_directories(parent);

        robot_mcap::RecorderOptions options;
        options.parent_directory = parent;
        options.session_id       = "session";
        options.queue_byte_limit = queue_bytes;
        options.durability       = durability;
        robot_mcap::Recorder recorder(options);
        check_ok(recorder.start());
        robot_mcap::ChannelId channel = 0;
        check_ok(recorder.register_channel(bench_channel(), channel));

        /// @note 载荷在计时循环外生成，submit 的数字只包含消息构造、队列和复制/转移成本。
        std::vector<std::vector<std::byte>> payloads;
        payloads.reserve(messages);
        for (std::uint32_t sequence = 0; sequence < messages; ++sequence) {
            payloads.push_back(robot_mcap_test::mock_payload(sequence, payload_bytes));
        }

        Measurement measurement;
        measurement.scenario                     = name;
        measurement.payload_bytes                = payload_bytes;
        measurement.messages                     = messages;
        measurement.queue_bytes                  = queue_bytes;
        measurement.submit_throughput_meaningful = !owned;
        measurement.submit_latency_ns.reserve(messages);

        /// @note 每条消息前后各取一次 steady_clock。owned 只移动 vector，交接成本接近计时开销
        ///       下限，所以 owned 的 p50 不用于回归判断（README 口径）。
        const auto submit_start = Clock::now();
        for (std::uint32_t sequence = 0; sequence < messages; ++sequence) {
            const auto               message_start = Clock::now();
            const std::uint64_t      log_time      = bench_log_time(sequence);
            robot_mcap::SubmitResult submitted;
            if (owned) {
                robot_mcap::OwnedMessage message;
                message.log_time_ns     = log_time;
                message.publish_time_ns = log_time;
                message.sequence        = sequence;
                message.data            = std::move(payloads[sequence]);
                submitted               = recorder.submit_owned(channel, std::move(message));
            } else {
                const robot_mcap::MessageView view{
                    log_time,
                    log_time,
                    payloads[sequence].data(),
                    payloads[sequence].size(),
                    sequence,
                    std::nullopt
                };
                submitted = recorder.submit_copy(channel, view);
            }
            measurement.submit_latency_ns.push_back(elapsed_ns(message_start, Clock::now()));
            check_submit(submitted);
            ++measurement.accepted;
        }
        measurement.submit_ns = elapsed_ns(submit_start, Clock::now());

        /// @note stop 等写线程排空队列并完成 MCAP 收尾与清单发布。README 的基线在 WSL 的 9p
        ///       输出目录上测得；限流点被归到单写线程和文件写入，那是依据代码路径和 strace 的
        ///       推断，不是完整剖析。换文件系统后 stop_ms 不能横比。
        const auto                   stop_start = Clock::now();
        const robot_mcap::StopResult stopped    = recorder.stop();
        measurement.stop_ns                     = elapsed_ns(stop_start, Clock::now());
        if (!stopped.ok()) {
            throw std::runtime_error("stop failed: " + stopped.error.detail);
        }
        if (stopped.file_state != robot_mcap::FileState::Finalized) {
            throw std::runtime_error("session did not finalize");
        }
        if (durability == robot_mcap::DurabilityMode::Sync &&
            stopped.durability_state != robot_mcap::DurabilityState::Confirmed) {
            throw std::runtime_error("sync stop did not confirm durability");
        }

        /// @note file_bytes 是完整 MCAP 文件大小，含 header、chunk 索引和 summary，不是 payload
        ///       总量；不要拿它和 messages × payload_bytes 直接换算吞吐。
        const auto session     = parent / "session";
        measurement.file_bytes = std::filesystem::file_size(session / "data_0000.mcap");
        const auto read        = robot_mcap_test::read_messages(session / "data_0000.mcap");
        measurement.read_back  = read.size();
        measurement.verified   = read.size() == messages;
        if (!measurement.verified) {
            throw std::runtime_error("read back count mismatch for " + name);
        }
        return measurement;
    }

    /// @brief 插件装配场景。
    /// @details StartContext 的 required_free_bytes=0 跳过磁盘余量预检；runtime.stop 走完整生命
    ///          周期（停止源、等待回调、finalize flow、释放插件），比 record_direct 的 stop() 多出
    ///          插件编排成本，两者不能横比。
    Measurement record_runtime(
        const std::filesystem::path& root,
        const std::string&           name,
        std::uint32_t                messages,
        std::size_t                  payload_bytes,
        std::uint64_t                queue_bytes
    ) {
        const auto parent = root / name;
        std::filesystem::remove_all(parent);
        std::filesystem::create_directories(parent);

        robot_mcap::RecorderOptions options;
        options.parent_directory = parent;
        options.session_id       = "runtime";
        options.queue_byte_limit = queue_bytes;
        auto recorder            = std::make_shared<robot_mcap::Recorder>(options);
        auto sink                = std::make_shared<robot_mcap::CoreRecordingSink>(recorder);
        auto flow =
            std::make_shared<robot_mcap::RecordingFlow>(robot_mcap::StartContext{parent, 0});

        robot_mcap_test::MockSourceConfig config;
        config.message_count = messages;
        config.payload_size  = payload_bytes;
        config.schema        = bench_schema();
        config.submit_owned  = true;

        robot_mcap::PluginRuntime runtime;
        check_ok(runtime.bind_host_service<robot_mcap::IRecordingSink>(sink, "IRecordingSink"));
        check_ok(
            runtime.add_plugin_factory("recording_flow", robot_mcap::recording_flow_factory(flow))
        );
        check_ok(runtime.add_plugin_factory(
            config.plugin_id,
            [config]() -> std::shared_ptr<robot_mcap::IPlugin> {
                return std::make_shared<robot_mcap_test::MockSourcePlugin>(config);
            }
        ));

        Measurement measurement;
        measurement.scenario      = name;
        measurement.payload_bytes = payload_bytes;
        measurement.messages      = messages;
        measurement.queue_bytes   = queue_bytes;

        /// @note runtime.start 包含 mock 的生成和提交循环，所以这一行是端到端装配成本。
        const auto start = Clock::now();
        check_ok(runtime.start({config.plugin_id, "recording_flow"}));
        measurement.submit_ns = elapsed_ns(start, Clock::now());
        if (!flow->recording()) {
            throw std::runtime_error("recording flow did not start");
        }

        const auto                          stop_start = Clock::now();
        const robot_mcap::RuntimeStopResult stopped    = runtime.stop();
        measurement.stop_ns                            = elapsed_ns(stop_start, Clock::now());
        if (!stopped.ok()) {
            throw std::runtime_error("runtime stop failed");
        }
        if (!flow->result().stop.has_value() || !flow->result().stop->ok() ||
            flow->result().stop->file_state != robot_mcap::FileState::Finalized) {
            throw std::runtime_error("runtime flow did not finalize the session");
        }
        measurement.accepted = messages;

        const auto session     = parent / "runtime";
        measurement.file_bytes = std::filesystem::file_size(session / "data_0000.mcap");
        const auto read        = robot_mcap_test::read_messages(session / "data_0000.mcap");
        measurement.read_back  = read.size();
        measurement.verified   = read.size() == messages;
        if (!measurement.verified) {
            throw std::runtime_error("read back count mismatch for " + name);
        }
        return measurement;
    }

    /// @brief 读回场景：读取 record-owned-1k 生成的会话。
    /// @details 套件顺序不能随意调整，单独运行前要先跑默认套件。这里 submit_* 列实际是读取阶段
    ///          耗时，stop_ms 恒为 0；逐条检查 sequence 连续，用于排除“条数碰巧对上但内容写坏了”
    ///          的情况。
    Measurement replay_read(
        const std::filesystem::path& session,
        const std::string&           name,
        std::size_t                  payload_bytes,
        std::uint64_t                expected_messages
    ) {
        const auto data_path = session / "data_0000.mcap";
        if (!std::filesystem::exists(data_path)) {
            throw std::runtime_error(
                name + " requires record-owned-1k; run the default suite first"
            );
        }
        Measurement measurement;
        measurement.scenario      = name;
        measurement.payload_bytes = payload_bytes;
        measurement.file_bytes    = std::filesystem::file_size(data_path);
        const auto start          = Clock::now();
        const auto messages       = robot_mcap_test::read_messages(data_path);
        measurement.submit_ns     = elapsed_ns(start, Clock::now());
        measurement.messages      = messages.size();
        measurement.read_back     = messages.size();
        measurement.verified      = !messages.empty() && messages.size() == expected_messages;
        if (!measurement.verified) {
            throw std::runtime_error("replay read count mismatch for " + name);
        }
        for (std::size_t index = 0; index < messages.size(); ++index) {
            if (messages[index].sequence != index) {
                throw std::runtime_error("replay read sequence gap for " + name);
            }
        }
        if (messages.front().sequence != 0 || messages.back().sequence != expected_messages - 1) {
            throw std::runtime_error("replay read sequence range mismatch for " + name);
        }
        return measurement;
    }

    /// @note 过载场景：1 MiB 预算远小于 1000 × 1 MiB 的提交量，预期同时出现接受和拒绝。
    /// @details
    /// @note 判据：拒绝原因只能是 QueueFull——其他错误说明录制器坏了，直接抛异常；接受和
    ///       拒绝都必须非零（否则场景不构成过载，也抛异常）；停止后 MCAP 读回条数必须等于
    ///       accepted。场景比的不是吞吐，而是满载时拒绝路径的行为和延迟。README 基线 5 次
    ///       都是 2 接受、998 拒绝（实测），具体数字取决于写线程抢走第一条的速度。
    Measurement overload(
        const std::filesystem::path& root,
        const std::string&           name,
        std::uint32_t                attempts,
        std::size_t                  payload_bytes,
        std::uint64_t                queue_bytes
    ) {
        const auto parent = root / name;
        std::filesystem::remove_all(parent);
        std::filesystem::create_directories(parent);

        robot_mcap::RecorderOptions options;
        options.parent_directory = parent;
        options.session_id       = "session";
        options.queue_byte_limit = queue_bytes;
        robot_mcap::Recorder recorder(options);
        check_ok(recorder.start());
        robot_mcap::ChannelId channel = 0;
        check_ok(recorder.register_channel(bench_channel(), channel));

        const auto          buffer   = robot_mcap_test::mock_payload(0, payload_bytes);
        const std::uint64_t log_time = bench_log_time(0);

        Measurement measurement;
        measurement.scenario                     = name;
        measurement.payload_bytes                = payload_bytes;
        measurement.messages                     = attempts;
        measurement.queue_bytes                  = queue_bytes;
        measurement.submit_throughput_meaningful = false;
        measurement.e2e_throughput_meaningful    = false;
        measurement.submit_latency_ns.reserve(attempts);

        const auto submit_start = Clock::now();
        for (std::uint32_t attempt = 0; attempt < attempts; ++attempt) {
            const auto message_start = Clock::now();
            const robot_mcap::MessageView
                view{log_time, log_time, buffer.data(), buffer.size(), attempt, std::nullopt};
            const robot_mcap::SubmitResult submitted = recorder.submit_copy(channel, view);
            measurement.submit_latency_ns.push_back(elapsed_ns(message_start, Clock::now()));
            if (submitted.ok()) {
                ++measurement.accepted;
            } else {
                /// @note overload 只接受 QueueFull。其他错误说明录制器坏了，不是过载。
                if (submitted.error != robot_mcap::SubmitError::QueueFull) {
                    throw std::runtime_error("overload produced a non-QueueFull submit error");
                }
                ++measurement.rejected;
            }
        }
        measurement.submit_ns = elapsed_ns(submit_start, Clock::now());
        if (measurement.accepted == 0 || measurement.rejected == 0) {
            throw std::runtime_error(
                "overload did not produce both accepted and rejected messages"
            );
        }

        const auto                   stop_start = Clock::now();
        const robot_mcap::StopResult stopped    = recorder.stop();
        measurement.stop_ns                     = elapsed_ns(stop_start, Clock::now());
        if (!stopped.ok()) {
            throw std::runtime_error("stop failed: " + stopped.error.detail);
        }

        const auto session     = parent / "session";
        measurement.file_bytes = std::filesystem::file_size(session / "data_0000.mcap");
        const auto read        = robot_mcap_test::read_messages(session / "data_0000.mcap");
        measurement.read_back  = read.size();
        measurement.verified   = measurement.accepted + measurement.rejected == attempts &&
                                 read.size() == measurement.accepted;
        if (!measurement.verified) {
            throw std::runtime_error("overload counts do not match for " + name);
        }
        return measurement;
    }

    /// @brief 场景名到参数的唯一映射。
    /// @details 命令行第三参数也走这里，保证单独运行与套件同参。各场景的 submit 列口径不同
    ///          （copy 含 memcpy、owned 只算交接、runtime 含 mock 生成、replay 是读取），数字只在
    ///          同一场景、同一环境的多次运行之间可比。
    Measurement run_named(const std::filesystem::path& root, const std::string& name) {
        if (name == "record-copy-1k") {
            return record_direct(
                root,
                name,
                kCopyMessages,
                kSmallPayload,
                kSmallQueue,
                false,
                robot_mcap::DurabilityMode::Close
            );
        }
        if (name == "record-owned-1k") {
            return record_direct(
                root,
                name,
                kOwnedMessages,
                kSmallPayload,
                kSmallQueue,
                true,
                robot_mcap::DurabilityMode::Close
            );
        }
        if (name == "record-owned-64k") {
            /// @note 大载荷场景把每条消息的写盘量从 1 KiB 提高到 64 KiB，和 1 KiB 场景一起区分
            ///       队列交接与写盘成本。
            return record_direct(
                root,
                name,
                kLargeMessages,
                kLargePayload,
                kLargeQueue,
                true,
                robot_mcap::DurabilityMode::Close
            );
        }
        if (name == "runtime-mock-1k") {
            return record_runtime(root, name, kRuntimeMessages, kSmallPayload, kRuntimeQueue);
        }
        if (name == "replay-read-1k") {
            return replay_read(
                root / "record-owned-1k" / "session",
                name,
                kSmallPayload,
                kOwnedMessages
            );
        }
        if (name == "sync-stop-1k") {
            /// @note 与其他直接录制场景的区别只在 stop：Sync 要求在发布前同步数据卷、元数据
            ///       和目录，stop_ms 因此受 fsync 限制（推断）。
            return record_direct(
                root,
                name,
                kSyncMessages,
                kSmallPayload,
                kSyncQueue,
                true,
                robot_mcap::DurabilityMode::Sync
            );
        }
        if (name == "overload") {
            return overload(root, name, kOverloadAttempts, kOverloadPayload, kOverloadQueue);
        }
        throw std::runtime_error("unknown scenario: " + name);
    }

    /// @note 固定顺序跑完整套件；replay-read-1k 依赖前面 record-owned-1k 的产物。任一场景抛
    ///       异常会中止后续场景，已打印的行仍然有效。
    int run_suite(const std::filesystem::path& root) {
        const std::vector<std::string> scenarios = {
            "record-copy-1k",
            "record-owned-1k",
            "record-owned-64k",
            "runtime-mock-1k",
            "replay-read-1k",
            "sync-stop-1k",
            "overload",
        };
        for (const auto& scenario : scenarios) {
            print_row(run_named(root, scenario));
        }
        return 0;
    }

}  // namespace

/// @brief 程序入口。
/// @param argc 参数个数。
/// @param argv 参数数组。
/// @return 进程退出码。
int main(int argc, char** argv) {
    try {
        if (argc != 2 && argc != 3) {
            std::cerr << "usage: robot_mcap_core_bench <output-dir> [scenario]\n";
            return 2;
        }
        const std::filesystem::path root = argv[1];
        std::filesystem::create_directories(root);
        /// @note 一次调用只输出单次测量，不做重复运行或统计。建立基线或判断回归时按 README
        ///       口径在同一机器上跑 5 次取中位数和 min/max；单次数字的抖动足以掩盖回归
        ///       （实测 record-copy-1k 的 p99 有一次约为其余运行的 5 倍）。
        print_environment(root);
        print_header();
        if (argc == 3) {
            print_row(run_named(root, argv[2]));
            return 0;
        }
        return run_suite(root);
    } catch (const std::exception& error) {
        std::cerr << "benchmark failed: " << error.what() << '\n';
        return 1;
    }
}
