#pragma once

// 录制核心的公共 API。一个 Recorder 对应一个会话目录、一条有界队列和一个写线程；
// 停止时排空队列、完成 MCAP、关闭时间旁路并按顺序发布清单。
// 磁盘形状和发布语义见 docs/contracts/session-v1.md，实现位于 src/recorder/。
// 调用方为每次录制新建实例，生命周期结束后不再复用。

#include "robot_mcap/io.hpp"
#include "robot_mcap/mcap_file.hpp"
#include "robot_mcap/types.hpp"

#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <future>
#include <memory>
#include <optional>
#include <string>
#include <vector>

namespace robot_mcap {

// 载荷所有权交给录制器的消息。成功提交后录制器接管 data；拒绝时 data 保持原样。
// 除 data 外，字段语义与 MessageView 相同。
struct OwnedMessage {
  std::uint64_t log_time_ns = 0;
  std::optional<std::uint64_t> publish_time_ns;
  std::uint32_t sequence = 0;
  std::optional<SourceClock> source_clock;
  std::vector<std::byte> data;
};

struct RecorderOptions {
  // 会话目录创建为 absolute(parent_directory) / session_id。
  std::filesystem::path parent_directory;
  // 1–64 个 ASCII 字母、数字、下划线或连字符，首字符必须是字母或数字。
  // 目录已存在时启动失败，旧会话不会被复用或覆盖。
  std::string session_id;
  // 队列中等待的载荷字节上限。正在写入的消息不再计数。Item、deque 和分配器
  // 开销不计入，所以进程内存会高于这个值，小消息多时差距更大。会超出上限的
  // 提交立即返回 SubmitError::QueueFull。
  std::uint64_t queue_byte_limit = 64ULL * 1024 * 1024;
  // MCAP 数据文件的打开选项；其中的 file_system 会被下面的 file_system 覆盖。
  FileOptions file_options;
  // Close 只关闭文件；Sync 额外同步数据、旁路、配置和清单临时文件，再同步目录，
  // 结果由 StopResult::durability_state 报告。同步失败会让停止整体失败。
  DurabilityMode durability = DurabilityMode::Close;
  // 所有会话产物（含 MCAP 数据文件）的 I/O 接缝，覆盖 file_options.file_system。
  // 为空时使用原生文件系统。
  std::shared_ptr<FileSystem> file_system;
};

// QueueFull、Stopped 和 WriterFailed 计入清单的 rejected 总数；InvalidArgument
// 是调用方错误，不计入源消息拒绝数。QueueFull 也包括单条消息超过整个会话预算，
// 这种消息永远不会被该录制器接受。
// 停止收尾冻结计数器后，新的提交即使被拒绝也不再计数。
enum class SubmitError {
  None,
  QueueFull,
  Stopped,
  WriterFailed,
  InvalidArgument,
};

struct SubmitResult {
  SubmitError error = SubmitError::None;
  // 被拒绝时说明具体原因和会话路径；成功时为空。
  Status status;

  bool ok() const noexcept { return error == SubmitError::None; }
};

// 数据卷的最终状态：Finalized 表示 MCAP 完整并且已重命名为正式文件；
// Partial 表示只留下 .partial 文件；Unknown 表示无法确认数据文件是否存在。
enum class FileState { Unknown, Partial, Finalized };
// 持久化请求的实际结果：NotRequested 对应 Close 模式；Confirmed 才是调用方
// 可以依赖的持久化证明；Failed 表示同步或发布失败，持久化无法确认。
enum class DurabilityState { NotRequested, Confirmed, Failed };
// 停止原因。Requested 表示调用方主动停止且没有更早的故障；其余值表示停止由
// 已记录的故障引起。StartFailure 表示 start() 失败，NotStarted 表示从未启动。
enum class StopReason {
  Requested,
  WriterFailure,
  TimingFailure,
  PublishFailure,
  StartFailure,
  NotStarted,
};

struct StopResult {
  FileState file_state = FileState::Unknown;
  // Close 模式下恒为 NotRequested。
  DurabilityState durability_state = DurabilityState::NotRequested;
  StopReason reason = StopReason::Requested;
  // 阻止干净停止的第一个失败；已发布清单里可能还有额外诊断。
  Status error;

  // 只表示没有错误；Sync 模式还要单独确认 durability_state == Confirmed。
  bool ok() const noexcept { return error.ok(); }
};

// 一个录制器拥有一个会话、一条队列和一个写线程。
// start()、register_channel()、submit_*() 和 stop_*() 可从不同线程调用；
// 内部用互斥量串行化状态，调用方不需要额外加锁。对象销毁时不得有其他线程在调用。
class Recorder {
public:
  explicit Recorder(RecorderOptions options);
  ~Recorder();

  Recorder(const Recorder&) = delete;
  Recorder& operator=(const Recorder&) = delete;

  // 校验选项、独占创建会话目录、写出配置快照并打开 .partial 数据文件。
  // 同一实例只能调用一次；失败后不会留下可用的录制器，之后 stop() 返回
  // StopReason::StartFailure。
  Status start();
  // 会话使用的绝对父目录。start() 之前返回解析后的 parent_directory 选项。
  std::filesystem::path parent_directory() const;
  // 录制期间注册通道。成功后 id 非 0；相同描述复用同一 id。
  // topic 描述冲突只拒绝本次注册，会话继续；底层 I/O 失败会停止接收消息，
  // 已收到的内容仍尽力落盘，并在清单诊断里记录。
  Status register_channel(const ChannelSpec& spec, ChannelId& id);
  // 复制载荷后返回，调用方可以立即复用 buffer；拒绝时不复制任何字节。
  SubmitResult submit_copy(ChannelId channel, MessageView message);
  // 只有结果被接受时才转移 data 的所有权；拒绝时调用方的 buffer 保持原样，
  // 可以重试。
  SubmitResult submit_owned(ChannelId channel, OwnedMessage&& message);

  // stop_async() 同步停止接收新消息，并返回排空队列、完成写入和发布产物的共享
  // 结果；stop() 等待同一个结果。写线程或时间旁路失败时录制器自行收尾，
  // 这个 future 无需 stop 调用也会就绪。
  // 从未 start() 时调用返回已就绪的错误结果（NotStarted），不消耗录制器；
  // start() 失败后返回缓存的 StartFailure。析构会执行 stop 并 join 写线程，
  // 可能阻塞到最长一次写入、载荷复制或同步完成。
  std::shared_future<StopResult> stop_async();
  StopResult stop();

private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};

}  // namespace robot_mcap
