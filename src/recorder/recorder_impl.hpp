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

    /// @brief Recorder 的私有实现。
    /// @details 控制路径（start/register_channel/submit/stop）与唯一写线程共享这个
    ///          结构，跨线程状态全部由下面两把锁和状态机约束。线程模型：调用线程只
    ///          入队和改控制状态；写线程 run() 出队、写 MCAP、追加旁路行，并在退出
    ///          前完成 finalize()。线程只可能在 start() 成功后存在。
    struct Recorder::Impl {
        /// @brief 生命周期状态；正常路径沿 Created -> Running -> Stopping -> Stopped 前进。
        /// @details start 在参数校验失败时停留在 Created；参数校验通过后目录创建或打开失败
        ///          时直接 Created -> Stopped（started 始终为 false）。Running 之外一律拒绝新
        ///          消息。所有读写都在 mutex 下。
        enum class State { Created, Running, Stopping, Stopped };

        /// @brief 队列元素。
        /// @details 提交时把通道策略和源时钟复制/移动进来，写线程处理消息时因此
        ///          不必再查 channels 表；data 独占载荷字节，出队后所有权归写线程。
        struct Item {
            ChannelId                    channel     = 0;  ///< 目标通道 ID。
            std::uint64_t                log_time_ns = 0;  ///< 记录时间，Unix epoch 纳秒。
            std::optional<std::uint64_t> publish_time_ns;  ///< 可选真实源发布时间。
            std::optional<SourceClock>   source_clock;     ///< 可选原始设备时钟值。
            std::uint32_t                sequence = 0;     ///< 数据源原生序号。
            /// @brief 提交时从通道描述快照来的发布时间策略。
            PublishTimePolicy      policy = PublishTimePolicy::LogTimeOnly;
            std::vector<std::byte> data;  ///< 独占载荷字节。
        };

        /// @brief 构造实现体，只接收配置，不做 I/O。
        /// @param recorder_options 录制配置，移动进 options。
        explicit Impl(RecorderOptions recorder_options) : options(std::move(recorder_options)) {
        }
        /// @brief 析构时收尾：若写线程已启动，先 stop_async() 再 join，等待 finalize 完成。
        /// @warning 销毁未停止的 Recorder 可能阻塞一次最长写入、载荷拷贝或磁盘同步。
        /// @note 吞掉异常是因为析构不能向外抛；真正的错误已通过 StopResult 交给 stop()。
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

        /// @brief 校验选项并启动写线程；一次实例只允许一次尝试，详见 Recorder::start()。
        /// @details 以下控制路径方法可由不同调用线程并发进入，各自在实现里加锁；
        ///          完整的前置条件和失败语义写在 recorder.cpp 对应函数上方。
        /// @return 成功时返回空 Status，失败时返回启动错误。
        Status start();
        /// @brief 注册通道并在 writer 与状态表里同步登记，详见 Recorder::register_channel()。
        /// @param spec 通道描述。
        /// @param id 成功时写入从 1 开始的通道 ID。
        /// @return 成功时返回空 Status。
        Status register_channel(const ChannelSpec& spec, ChannelId& id);
        /// @brief 复制载荷后入队，详见 Recorder::submit_copy()。
        /// @param channel 已注册的通道 ID。
        /// @param message 只读消息视图。
        /// @return 提交结果。
        SubmitResult submit_copy(ChannelId channel, const MessageView& message);
        /// @brief 移动载荷后入队，详见 Recorder::submit_owned()。
        /// @param channel 已注册的通道 ID。
        /// @param message 右值消息，成功时 data 所有权转移。
        /// @return 提交结果。
        SubmitResult submit_owned(ChannelId channel, OwnedMessage&& message);
        /// @brief 请求停止并返回共享 future，详见 Recorder::stop_async()。
        /// @return 最终停止结果的共享 future。
        std::shared_future<StopResult> stop_async();
        /// @brief 阻塞等待停止结果，详见 Recorder::stop()。
        /// @return 最终停止结果。
        StopResult stop();

        /// @brief 写线程入口。
        /// @details 等待队列或停止/失败信号；失败时丢弃剩余队列并进入 finalize()。
        ///          noexcept 对失败路径的代价见 recorder_writer.cpp 中 run() 上方说明。
        void run() noexcept;
        /// @brief 写线程处理一条消息。
        /// @details 只由写线程调用：先写 MCAP 再追加旁路行；失败以 latch + diagnostic 发布。
        /// @param item 从队列取出的消息元素。
        void process(Item item);
        /// @brief 写线程收尾，按固定顺序发布产物并 set_value。
        /// @details 只在正常停止或失败路径下由写线程调用一次；start() 失败时没有写线程，
        ///          stop_async() 直接返回已就绪的 StartFailure，不经过这里。
        /// @return 本次录制的最终停止结果。
        StopResult finalize() noexcept;
        /// @brief 提交前校验。
        /// @pre 调用者必须持有 mutex。
        /// @param channel 目标通道 ID。
        /// @param size 载荷字节数。
        /// @param payload_pointer_ok 非空载荷是否提供了有效指针。
        /// @param publish_time_ns 可选的源发布时间。
        /// @param source_clock 可选的源时钟描述。
        /// @param policy 成功时写入该通道的发布时间策略。
        /// @details 校验状态、通道、载荷指针、发布时间策略和队列预算；状态校验时（已启动
        ///          且未冻结）的停止提交与队列满一样累计 rejected，参数错误不计数。
        /// @return 提交结果。
        SubmitResult check_submission(
            ChannelId                           channel,
            std::uint64_t                       size,
            bool                                payload_pointer_ok,
            const std::optional<std::uint64_t>& publish_time_ns,
            const std::optional<SourceClock>&   source_clock,
            PublishTimePolicy&                  policy
        );
        /// @brief 失败记录辅助函数。
        /// @details 只由写线程调用；函数自己获取 mutex，调用点不得已持有 mutex（持有
        ///          writer_mutex 可以，因为锁顺序是 writer_mutex -> mutex）。
        /// @param writer_io true 置 writer_failed，false 置 timing_failed。
        /// @param status 失败状态，首个错误保留为 primary_error。
        /// @param item 出错的消息，非空时补记通道和时间。
        /// @param action 诊断里的动作字符串。
        void record_failure(
            bool          writer_io,
            const Status& status,
            const Item*   item,
            const char*   action = "retain_partial_and_reject_new_messages"
        );
        /// @brief 记录会话级失败，只置通用 failed latch。
        /// @param status 失败状态。
        /// @param code 诊断代码。
        /// @param action 诊断里的动作字符串。
        void record_session_error(const Status& status, const char* code, const char* action);
        /// @brief 记录产物发布阶段失败，行为同 record_session_error。
        /// @param status 失败状态。
        /// @param code 诊断代码。
        /// @param action 诊断里的动作字符串。
        void record_publish_failure(
            const Status& status,
            const char*   code,
            const char*   action = "retain_artifact_for_diagnosis"
        );

        /// @brief 构造后不再修改、读取不需要加锁的录制配置。
        RecorderOptions options;

        /// @brief start() 在 mutex 下赋值这三项，且只有成功后才创建写线程，此后视为只读；
        ///        写线程和 finalize() 不加锁读取，依靠线程创建提供的 happens-before。
        ///        运行期错误状态大多以 session_directory 为 path，启动前参数校验错误可能为空。
        std::shared_ptr<FileSystem> file_system;
        /// @brief 会话目录与发布顺序的持有者；create() 在 start() 里调用。
        std::shared_ptr<detail::SessionArtifacts> artifacts;
        /// @brief 本会话的绝对目录；清单、诊断和运行期 Status.path 通常以它为根
        ///        （启动前参数校验错误可能为空路径）。
        std::filesystem::path session_directory;

        /// @brief 以下状态全部由 mutex 保护。
        /// @details 一把状态锁同时保护生命周期、队列、通道表、统计和诊断；数据卷本身由
        ///          writer_mutex 保护。condition 与它配对，写线程在这里等待工作。
        std::mutex mutex;
        /// @brief 与 mutex 配对，写线程在它上面等待队列或停止信号。
        std::condition_variable condition;
        /// @brief 生命周期状态；只有 Running 接受新消息，转换都在 mutex 下完成。
        State state = State::Created;
        /// @brief start() 是否成功过。停止后仍为 true，用来区分“从未启动”和“已停止”；
        ///        stop_async 依赖它决定返回现造结果还是共享 future。
        bool started = false;
        /// @brief start() 是否进入过。一个 Recorder 只允许一次启动尝试，失败也不重试。
        bool start_attempted = false;
        /// @brief 停止信号：stop_async 和任意失败路径都会置位。正常停止时写线程先排空
        ///        队列，失败时直接丢弃；置位后 state 至少是 Stopping，提交在 Running 之外
        ///        一律被拒绝。
        bool stop_requested = false;
        /// @brief 失败 latch，只置不清。failed 决定会话终态；writer_failed/timing_failed
        ///        细分原因，并决定 finalize() 里 StopReason 的优先级。
        bool failed = false;
        /// @brief 数据卷写失败的细分 latch；见 failed。
        bool writer_failed = false;
        /// @brief 时间旁路写失败的细分 latch；见 failed。
        bool timing_failed = false;
        /// @brief finalize() 拍统计快照前置位。此后到达的提交不再计入 rejected，保证清单
        ///        统计与发布时刻一致。
        bool counters_frozen = false;
        /// @brief 有界队列。queue_bytes 只统计载荷字节，不含 Item、deque 和节点开销，
        ///        所以实际内存略高于 options.queue_byte_limit。
        std::deque<Item> queue;
        /// @brief queue 中载荷字节总数；与 queue 同进同出。
        std::uint64_t queue_bytes = 0;
        /// @brief 已注册通道描述。register_channel 在 writer_mutex + mutex 下写入；
        ///        submit 读发布时间策略，失败记录读 topic，finalize 复制进清单。
        std::map<ChannelId, ChannelSpec> channels;
        /// @brief 失败诊断，每条失败路径追加一条；finalize 原样复制进清单。
        std::vector<detail::Diagnostic> diagnostics;
        /// @brief 会话计数：accepted/rejected 由提交线程在 mutex 下递增；writer_processed
        ///        只由写线程递增；finalized_messages 到 finalize 才确定。
        detail::Statistics statistics;
        /// @brief 写线程处理过的消息里 log_time 的最小/最大值；数据卷未完成时清单填 null。
        std::optional<std::uint64_t> first_log_time_ns;
        /// @brief 写线程处理过的消息里 log_time 的最大值；与 first_log_time_ns 成对使用。
        std::optional<std::uint64_t> last_log_time_ns;
        /// @brief start() 的失败原因；started 为 false 且它非空时，stop_async 直接返回它。
        ///        参数校验失败发生在创建写线程前，也会写入这里供之后 stop_async 返回。
        Status start_error;
        /// @brief 停止时的根因（第一个失败），最终复制进 StopResult.error。
        Status primary_error;

        /// @brief 以下由 writer_mutex 保护。
        /// @details 所有 McapFile 调用都必须串行：register_channel 与写线程的 write/finish
        ///          可能并发。锁顺序固定为先 writer_mutex 后 mutex，反向获取会死锁。
        std::mutex writer_mutex;
        /// @brief 数据卷写入器；is_open() 是写线程判断 writer 状态的权威来源，
        ///        writer_failed 只是发布给提交线程的镜像（在 mutex 下）。register_channel
        ///        同步登记 channels 时与 mutex 一起持有，锁顺序 writer_mutex -> mutex。
        std::unique_ptr<McapFile> writer;

        /// @brief 以下成员不参与上面的锁。
        /// @details thread 只在 start() 中创建，析构时 join。
        std::thread thread;
        /// @brief 停止结果只由 finalize() set_value 一次；future 在 start() 中创建并共享给
        ///        所有 stop() 调用者，因此多个线程可以等待同一个结果。
        std::promise<StopResult> promise;
        /// @brief 所有 stop() 调用者共享的停止结果；由 promise 设置一次。
        std::shared_future<StopResult> future;
    };

}  // namespace robot_mcap
