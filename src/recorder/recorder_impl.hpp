#pragma once

#include <condition_variable>
#include <cstddef>
#include <cstdint>
#include <deque>
#include <filesystem>
#include <future>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <thread>
#include <utility>
#include <vector>

#include "robot_mcap/recorder.hpp"
#include "session/session_artifacts.hpp"

namespace robot_mcap {

    // Recorder 的私有实现。控制路径（start/register_channel/submit/stop）与唯一
    // 写线程共享这个结构，跨线程状态全部由下面两把锁和状态机约束。
    // 线程模型：调用线程只入队和改控制状态；写线程 run() 出队、写 MCAP、追加
    // 旁路行，并在退出前完成 finalize()。线程只可能在 start() 成功后存在。
    struct Recorder::Impl {
        // 生命周期只沿 Created -> Running -> Stopping -> Stopped 前进。
        // start 在参数校验之后失败时直接 Created -> Stopped；校验失败则停留在
        // Created（started 始终为 false）。Running 之外一律拒绝新消息。
        // 所有读写都在 mutex 下。
        enum class State { Created, Running, Stopping, Stopped };

        // 队列元素。提交时把通道策略和源时钟复制/移动进来，写线程处理消息时因此
        // 不必再查 channels 表；data 独占载荷字节，出队后所有权归写线程。
        struct Item {
            ChannelId                    channel     = 0;
            std::uint64_t                log_time_ns = 0;
            std::optional<std::uint64_t> publish_time_ns;
            std::optional<SourceClock>   source_clock;
            std::uint32_t                sequence = 0;
            PublishTimePolicy            policy   = PublishTimePolicy::LogTimeOnly;
            std::vector<std::byte>       data;
        };

        explicit Impl(RecorderOptions recorder_options) : options(std::move(recorder_options)) {
        }
        // 析构负责收尾：若写线程已启动，先 stop_async() 再 join，等待 finalize 完成，
        // 因此销毁未停止的 Recorder 可能阻塞一次最长写入、载荷拷贝或磁盘同步。
        // 吞掉异常是因为析构不能向外抛；真正的错误已通过 StopResult 交给 stop()。
        ~Impl() {
            if (thread.joinable()) {
                try {
                    stop_async();
                } catch (...) {
                }
                try {
                    thread.join();
                } catch (...) {
                }
            }
        }

        // 控制路径。可由不同调用线程并发进入，各自在实现里加锁；前置条件和失败
        // 语义写在 recorder.cpp 对应函数上方。
        Status                         start();
        Status                         register_channel(const ChannelSpec& spec, ChannelId& id);
        SubmitResult                   submit_copy(ChannelId channel, const MessageView& message);
        SubmitResult                   submit_owned(ChannelId channel, OwnedMessage&& message);
        std::shared_future<StopResult> stop_async();
        StopResult                     stop();

        // 写线程入口。等待队列或停止/失败信号；失败时丢弃剩余队列并进入
        // finalize()。noexcept 对失败路径的代价见 run() 上方说明。
        void run() noexcept;
        // 只由写线程调用：先写 MCAP 再追加旁路行；失败以 latch + diagnostic 发布。
        void process(Item item);
        // 只由写线程在 run() 退出时调用一次，按固定顺序收尾并 set_value。
        StopResult finalize() noexcept;
        // 调用者必须持有 mutex。校验状态、通道、载荷指针、发布时间策略和队列预算；
        // 成功时通过 policy 返回通道策略。只有 QueueFull 会在这里累计 rejected。
        SubmitResult check_submission(
            ChannelId                           channel,
            std::uint64_t                       size,
            bool                                payload_pointer_ok,
            const std::optional<std::uint64_t>& publish_time_ns,
            const std::optional<SourceClock>&   source_clock,
            PublishTimePolicy&                  policy
        );
        // 失败记录辅助函数，只由写线程调用；函数自己获取 mutex，调用点不得已持有
        // mutex（持有 writer_mutex 可以，因为锁顺序是 writer_mutex -> mutex）。
        void record_failure(
            bool          writer_io,
            const Status& status,
            const Item*   item,
            const char*   action = "retain_partial_and_reject_new_messages"
        );
        void record_session_error(const Status& status, const char* code, const char* action);
        void record_publish_failure(
            const Status& status,
            const char*   code,
            const char*   action = "retain_artifact_for_diagnosis"
        );

        // 构造后不再修改，读取不需要加锁。
        RecorderOptions options;

        // start() 在 mutex 下赋值，且只有成功后才创建写线程，此后视为只读；写线程和
        // finalize() 不加锁读取，依靠线程创建提供的 happens-before。session_directory
        // 也是所有 Status.path 的来源。
        std::shared_ptr<FileSystem>               file_system;
        std::shared_ptr<detail::SessionArtifacts> artifacts;
        std::filesystem::path                     session_directory;

        // ---- 以下状态全部由 mutex 保护 ----
        // 一把状态锁同时保护生命周期、队列、通道表、统计和诊断；数据卷本身由
        // writer_mutex 保护。condition 与它配对，写线程在这里等待工作。
        std::mutex              mutex;
        std::condition_variable condition;
        // 只有 Running 接受新消息；转换都在 mutex 下完成。
        State state = State::Created;
        // start() 是否成功过。停止后仍为 true，用来区分“从未启动”和“已停止”；
        // stop_async 依赖它决定返回现造结果还是共享 future。
        bool started = false;
        // start() 是否进入过。一个 Recorder 只允许一次启动尝试，失败也不重试。
        bool start_attempted = false;
        // 停止信号：stop_async 和任意失败路径都会置位。正常停止时写线程先排空
        // 队列；失败时直接丢弃。置位后 state 至少是 Stopping，提交一律被拒绝。
        bool stop_requested = false;
        // 失败 latch，只置不清。failed 决定会话终态；writer_failed/timing_failed
        // 细分原因，并决定 finalize() 里 StopReason 的优先级。
        bool failed        = false;
        bool writer_failed = false;
        bool timing_failed = false;
        // finalize() 拍统计快照前置位。此后到达的提交不再计入 rejected，保证清单
        // 统计与发布时刻一致。
        bool counters_frozen = false;
        // 有界队列。queue_bytes 只统计载荷字节，不含 Item、deque 和节点开销，
        // 所以实际内存略高于 options.queue_byte_limit。
        std::deque<Item> queue;
        std::uint64_t    queue_bytes = 0;
        // 已注册通道描述。register_channel 在 writer_mutex + mutex 下写入；
        // submit 读发布时间策略，失败记录读 topic，finalize 复制进清单。
        std::map<ChannelId, ChannelSpec> channels;
        // 失败诊断，每条失败路径追加一条；finalize 原样复制进清单。
        std::vector<detail::Diagnostic> diagnostics;
        // accepted/rejected 由提交线程在 mutex 下递增；writer_processed 只由写线程
        // 递增；finalized_messages 到 finalize 才确定。
        detail::Statistics statistics;
        // 写线程处理过的消息里 log_time 的最小/最大值；数据卷未完成时清单填 null。
        std::optional<std::uint64_t> first_log_time_ns;
        std::optional<std::uint64_t> last_log_time_ns;
        // start() 的失败原因；started 为 false 且它非空时，stop_async 直接返回它。
        Status start_error;
        // 停止时的根因（第一个失败），最终复制进 StopResult.error。
        Status primary_error;

        // ---- 以下由 writer_mutex 保护 ----
        // 所有 McapFile 调用都必须串行：register_channel 与写线程的 write/finish
        // 可能并发。锁顺序固定为先 writer_mutex 后 mutex，反向获取会死锁。
        std::mutex writer_mutex;
        // is_open() 是写线程判断 writer 状态的权威来源；writer_failed 只是发布给
        // 提交线程的镜像（在 mutex 下）。
        std::unique_ptr<McapFile> writer;

        // ---- 线程与停止结果，不参与上面的锁 ----
        // 只在 start() 中创建，析构时 join。
        std::thread thread;
        // 停止结果只由 finalize() set_value 一次；future 在 start() 中创建并共享给
        // 所有 stop() 调用者，因此多个线程可以等待同一个结果。
        std::promise<StopResult>       promise;
        std::shared_future<StopResult> future;
    };

}  // namespace robot_mcap
