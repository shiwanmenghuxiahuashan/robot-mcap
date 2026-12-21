#pragma once

/// @file
/// @brief 确定性 mock 数据源，只使用公共插件接口。
/// @details record_replay_test 用它验证宿主装配路径，core_bench 用它提供稳定负载；录制核心
///          不包含本文件。关键不变量：同一配置每次产生完全相同的 payload、log time、publish
///          time 和 wire sequence；所有值都由 index 和配置直接算出，不使用系统时钟或随机数。

#include <cstddef>
#include <cstdint>
#include <memory>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include "robot_mcap/plugin_runtime.hpp"
#include "robot_mcap/recording_flow.hpp"
#include "robot_mcap/types.hpp"

namespace robot_mcap_test {

    /// @brief MockSourcePlugin 的配置。
    /// @details 测试和 benchmark 共用这份配置和载荷公式；测试侧另写一份期望公式，避免拿被测
    ///          路径自己的输出当期望值。
    struct MockSourceConfig {
        std::string                           plugin_id = "mock.source";      ///< 插件 id。
        std::string                           topic     = "/mock/telemetry";  ///< 录制 topic。
        std::string                           message_encoding = "cdr";       ///< 消息编码。
        std::optional<robot_mcap::SchemaSpec> schema;                ///< 空表示无 Schema 通道。
        std::uint32_t                         message_count = 2048;  ///< 提交的消息数。
        std::size_t   payload_size      = 128;            ///< 至少 4 字节，前 4 字节承载 sequence。
        std::uint64_t start_log_time_ns = 1'000'000'000;  ///< 1 s，避免 0 被当作未设置。
        std::uint64_t log_time_step_ns  = 1'000'000;      ///< 1 ms/条，默认约 2.05 s 流。
        /// @brief publish_time 与 log_time 的差值。
        /// @details 相差 7 ns，两者相等就无法发现字段写反或回填。
        std::uint64_t publish_time_offset_ns = 7;
        /// @brief 非连续序号能发现“按写入顺序重新编号”的实现错误。
        std::uint32_t sequence_stride = 3;
        /// @brief 非零起点让“从 0 开始重新编号”的错误也无处隐藏。
        std::uint32_t sequence_offset = 7;
        /// @brief PerMessage/SourceRequired 时每条都提交 publish time；LogTimeOnly 时提交
        ///        nullopt，由写入器回填 log_time，用来覆盖两条时间策略分支。
        robot_mcap::PublishTimePolicy publish_time_policy =
            robot_mcap::PublishTimePolicy::PerMessage;
        /// @brief true 走 submit_owned，false 走 submit_copy；两条路径的所有权语义不同。
        bool submit_owned = true;
    };

    /// @brief 构造 mock 载荷。
    /// @details 载荷至少 4 字节，前 4 字节写序号的小端编码，其余字节用固定模式。小端编码让读回
    ///          端能按字节位置检查截断和错位；固定 0xA5 让越界或截断写入更容易暴露。用 wire
    ///          sequence 而非 index 编码，重放时序号和载荷必须一起原样保留，按新序号重写载荷的
    ///          实现会失败。
    /// @param sequence 消息序号。
    /// @param size 载荷大小。
    /// @return 载荷字节。
    inline std::vector<std::byte> mock_payload(std::uint32_t sequence, std::size_t size) {
        std::vector<std::byte> payload(size < 4 ? 4 : size, std::byte{0xA5});
        for (std::size_t index = 0; index < 4; ++index) {
            payload[index] = static_cast<std::byte>((sequence >> (8 * index)) & 0xFFU);
        }
        return payload;
    }

    /// @brief log time 按 index 线性递增，没有重复。
    /// @details 测试可按公式精确重建，不依赖系统时钟。
    /// @param config mock 配置。
    /// @param index 消息下标。
    /// @return log time，纳秒。
    inline std::uint64_t mock_log_time(const MockSourceConfig& config, std::uint32_t index) {
        return config.start_log_time_ns +
               static_cast<std::uint64_t>(index) * config.log_time_step_ns;
    }

    /// @brief wire sequence = offset + index * stride：非零、非连续，偏离公式即失败。
    /// @details 录制端必须原样保存源序号，不能按写入顺序重新编号。
    /// @param config mock 配置。
    /// @param index 消息下标。
    /// @return 源序号。
    inline std::uint32_t mock_wire_sequence(const MockSourceConfig& config, std::uint32_t index) {
        return config.sequence_offset + index * config.sequence_stride;
    }

    /// @brief 只通过公共插件接口工作的 mock 数据源。
    /// @details apply() 取 IMessageSink 和 IRecordingStatus；activate() 确认核心已启动后注册
    ///          通道并同步提交全部消息。没有后台生产线程，activate 返回时数据已全部入队或已
    ///          失败。调用方必须让队列预算大于单次 activate 的总载荷，否则得到的是 QueueFull
    ///          而不是数据路径结果。
    class MockSourcePlugin final : public robot_mcap::IPlugin {
       public:
        /// @brief 用配置构造 mock 插件。
        /// @param config mock 配置。
        explicit MockSourcePlugin(MockSourceConfig config) : config_(std::move(config)) {
        }

        robot_mcap::PluginDescriptor describe() const override {
            robot_mcap::PluginDescriptor descriptor;
            descriptor.id = config_.plugin_id;
            /// @note 同时依赖 IMessageSink 和 IRecordingStatus：后者是排序约束，保证运行时先
            ///       activate RecordingFlow（核心已启动），再 activate 本插件。
            descriptor.
                requires
            = {
                robot_mcap::require_service<robot_mcap::IMessageSink>("IMessageSink"),
                robot_mcap::require_service<robot_mcap::IRecordingStatus>("IRecordingStatus"),
            };
            return descriptor;
        }

        void apply(robot_mcap::Context& context, robot_mcap::Scope&) override {
            /// @note apply 只抓服务；注册 channel 留到 activate，因为只有那时核心才保证已启动。
            sink_   = context.require<robot_mcap::IMessageSink>();
            status_ = context.require<robot_mcap::IRecordingStatus>();
        }

        robot_mcap::Status activate() override {
            /// @note 顺序错误在这里显式失败，而不是等 register_channel 报一个含糊错误。
            if (!status_->recording()) {
                return {"mock_activate", {}, "recording flow is not started"};
            }
            /// @note payload 公式要求前 4 字节写 sequence，小于 4 字节直接拒绝。
            if (config_.payload_size < 4) {
                return {"mock_activate", {}, "payload_size must be at least 4 bytes"};
            }
            const robot_mcap::ChannelSpec channel_spec{
                config_.topic,
                config_.message_encoding,
                config_.schema,
                config_.publish_time_policy
            };
            const robot_mcap::Status registered = sink_->register_channel(channel_spec, channel_);
            if (!registered.ok()) {
                return registered;
            }
            /// @note LogTimeOnly 通道不能提供源发布时间，否则写入器会拒绝；其余策略都提交。
            const bool with_publish_time =
                config_.publish_time_policy != robot_mcap::PublishTimePolicy::LogTimeOnly;
            /// @note 同步提交即可覆盖录制契约，测试不需要额外的生产线程。
            for (std::uint32_t index = 0; index < config_.message_count; ++index) {
                const std::uint32_t sequence = mock_wire_sequence(config_, index);
                auto                payload  = mock_payload(sequence, config_.payload_size);
                const std::uint64_t log_time = mock_log_time(config_, index);
                const std::optional<std::uint64_t> publish_time =
                    with_publish_time
                        ? std::optional<std::uint64_t>(log_time + config_.publish_time_offset_ns)
                        : std::nullopt;
                if (config_.submit_owned) {
                    robot_mcap::OwnedMessage message;
                    message.log_time_ns     = log_time;
                    message.publish_time_ns = publish_time;
                    message.sequence        = sequence;
                    message.data            = std::move(payload);
                    const robot_mcap::SubmitResult submitted =
                        sink_->submit_owned(channel_, std::move(message));
                    if (!submitted.ok()) {
                        return submitted.status;
                    }
                } else {
                    /// @note view 指向循环内的局部 payload；submit_copy 必须在返回前完成拷贝，
                    ///       当前 IMessageSink 契约是同步的，view 不需要活过这次调用。
                    const robot_mcap::MessageView view{
                        log_time,
                        publish_time,
                        payload.data(),
                        payload.size(),
                        sequence,
                        std::nullopt
                    };
                    const robot_mcap::SubmitResult submitted = sink_->submit_copy(channel_, view);
                    if (!submitted.ok()) {
                        return submitted.status;
                    }
                }
            }
            return {};
        }

       private:
        MockSourceConfig                              config_;       ///< mock 配置。
        std::shared_ptr<robot_mcap::IMessageSink>     sink_;         ///< 消息接收服务。
        std::shared_ptr<robot_mcap::IRecordingStatus> status_;       ///< 录制状态服务。
        robot_mcap::ChannelId                         channel_ = 0;  ///< 已注册通道 ID。
    };

}  // namespace robot_mcap_test
