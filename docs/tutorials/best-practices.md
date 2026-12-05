# robot-mcap 使用教程：核心录制与 ROS 2 接入最佳实践

> 生成日期：2026-12-05。行号基于当前工作树，修改代码后可能漂移；以文件路径和函数名为准。
>
> 适用对象：已经能构建项目，准备把录制能力接入自己进程或 ROS 2 节点的工程师。想先补 C++ 语法，读 [modern-cpp-robot-mcap.md](modern-cpp-robot-mcap.md)。该教程生成于 2026-11-15，`src/` 在 2026-11-29 改成按业务能力分包，教程里的路径和行号会漂移。概念仍然有效，当前路径以本文附录 A 和 [模块布局](../architecture/module-layout.md) 为准。可运行的配套代码在 [examples/README.md](../../examples/README.md)。
>
> 验证环境：核心测试在 WSL Ubuntu 22.04 实测 4/4 通过，ROS 2 测试在 WSL Ubuntu 24.04 Jazzy 实测 1/1 通过。Windows 原生构建没有验证。
>
> 本文是教程。每章给出一个可以检查的结果。完整实现以测试为准，代码片段省略了部分错误处理。

## 目录

- [第 0 章 先做选择](#第-0-章-先做选择)
- [第 1 章 核心录制最小路径](#第-1-章-核心录制最小路径)
- [第 2 章 会话产物与失败语义](#第-2-章-会话产物与失败语义)
- [第 3 章 队列、背压和诊断](#第-3-章-队列背压和诊断)
- [第 4 章 插件运行时装配](#第-4-章-插件运行时装配)
- [第 5 章 写一个 source 插件](#第-5-章-写一个-source-插件)
- [第 6 章 接入 ROS 2](#第-6-章-接入-ros-2)
- [第 7 章 已知限制](#第-7-章-已知限制)
- [第 8 章 上线检查清单](#第-8-章-上线检查清单)
- [第 9 章 练习](#第-9-章-练习)
- [附录 A 文件地图](#附录-a-文件地图)
- [附录 B 参考资料](#附录-b-参考资料)

---

## 第 0 章 先做选择

### 本章目标

- 判断该用 rosbag2 还是 robot-mcap。
- 知道这本教程会带你构建什么。

### 0.1 项目定位

robot-mcap 是一个不依赖 ROS 的 C++17 MCAP 录制核心。一个 `Recorder` 对应一个会话目录、一条有界队列和一个写线程。插件运行时负责装配数据源。ROS 2 适配层只是可选插件，核心不包含 ROS 头文件。

MCAP 是 Foxglove 的机器人日志容器格式，`rosbag2` 也能读写它。项目当前覆盖单文件 MCAP、会话清单、时间旁路和确定性失败语义；没有压缩、分卷、CLI 和 rosbag2 storage plugin。

### 0.2 什么时候用 rosbag2

只录 ROS 2 bag，下游用 `ros2 bag`、Foxglove 或 rosbag2 工具，直接用 rosbag2。这个项目的性能与 rosbag2 打平，维护成本更高。性能结论来自 `TODO/2026-11-29-custom-recorder-value.md` 和 [benchmark 报告](../reports/2026-11-29-benchmark.md)。ROS 2 能力差距和维护成本见 [ROS 2 写入器调研](../research/2026-11-11-ros2-writer-comparison.md)。

rosbag2 更适合这些需求：

- 需要 MCAP ROS 2 profile、Channel QoS 和类型哈希完整落入 MCAP。
- 需要压缩、分卷、成熟 CLI 和长期生态维护。
- 只需要标准 bag 产物，不需要额外的会话清单或逐消息时间证据。

### 0.3 什么时候用 robot-mcap

需要下面任意一条时，保留 robot-mcap：

- 同一套录制器要接非 ROS 数据源。
- 下游需要 `manifest.json`、`recording-config.json` 或 `timing.ndjson`。
- 需要区分文件完成、持久化确认和停止原因。
- 需要确定性的故障注入测试和插件生命周期。

这种情况下，先修 ROS 适配层的 P1 问题，再谈生产接入。第 7 章列出当前限制。

### 0.4 本教程构建什么

教程分两段。第一段用核心 `Recorder` 写一个 3 条消息的会话，检查盘上产物。第二段用插件运行时接 ROS 2 数据源，写 `metadata.yaml`，再用 `ros2 bag info`、`ros2 bag play` 和独立订阅端验证。

### 完成标志

你能说清选择理由，并知道选 robot-mcap 要承担哪些限制。

---

## 第 1 章 核心录制最小路径

可运行的完整版本是 `examples/01_core_record.cpp`。下面的 demo 用来逐步讲最小动作；跑通示例后再对照源码更轻松。

### 本章目标

- 构建并运行一个最小录制程序。
- 看到会话目录和三个必需产物。

### 1.1 构建核心

在 WSL Ubuntu 22.04 里执行：

```sh
cd /mnt/d/dev/robot-mcap
cmake -S . -B build/core -DBUILD_TESTING=ON
cmake --build build/core
ctest --test-dir build/core --output-on-failure
```

第一次配置需要联网拉取 Foxglove MCAP。离线环境设置 `FETCHCONTENT_SOURCE_DIR_FOXGLOVE_MCAP`。

预期结果：4 个测试全部通过。

### 1.2 最小程序

把下面的代码保存为仓库根目录的 `demo.cpp`。

```cpp
#include "robot_mcap/recorder.hpp"

#include <cstddef>
#include <cstdint>
#include <iostream>
#include <optional>
#include <string>
#include <vector>

int main() {
  const std::string session_id = "demo-001";
  robot_mcap::RecorderOptions options;
  options.parent_directory = "sessions";
  options.session_id = session_id;
  options.queue_byte_limit = 8ULL * 1024 * 1024;

  robot_mcap::Recorder recorder(options);
  if (auto status = recorder.start(); !status.ok()) {
    std::cerr << status.operation << ": " << status.detail << "\n";
    return 1;
  }

  robot_mcap::ChannelId channel = 0;
  const robot_mcap::ChannelSpec channel_spec{
      "/demo", "raw", std::nullopt,
      robot_mcap::PublishTimePolicy::LogTimeOnly};
  if (auto status = recorder.register_channel(channel_spec, channel);
      !status.ok()) {
    std::cerr << status.operation << ": " << status.detail << "\n";
    return 1;
  }

  std::vector<std::byte> payload(16, std::byte{0x2A});
  for (std::uint64_t index = 0; index < 3; ++index) {
    const robot_mcap::MessageView view{
        index * 1'000'000ULL, std::nullopt, payload.data(), payload.size(), 0,
        std::nullopt};
    if (auto submitted = recorder.submit_copy(channel, view);
        !submitted.ok()) {
      std::cerr << submitted.status.operation << ": "
                << submitted.status.detail << "\n";
      return 1;
    }
  }

  const robot_mcap::StopResult stopped = recorder.stop();
  if (!stopped.ok()) {
    std::cerr << stopped.error.operation << ": " << stopped.error.detail
              << "\n";
    return 1;
  }
  std::cout << "session: " << recorder.parent_directory() / session_id << "\n";
  return 0;
}
```

在 `CMakeLists.txt` 里临时加两行。先保留到第 9 章的练习结束；后面的练习会继续用这个目标。删除后 `cmake --build --target robot_mcap_demo` 会直接退出 0，不会重新编译，练习会拿到旧二进制。

```cmake
add_executable(robot_mcap_demo demo.cpp)
target_link_libraries(robot_mcap_demo PRIVATE robot_mcap)
```

构建并运行：

```sh
cmake --build build/core --target robot_mcap_demo
./build/core/robot_mcap_demo
```

预期结果：程序打印 `session: ".../sessions/demo-001"`，退出码为 0。`std::filesystem::path` 的输出带引号。

### 1.3 检查盘上产物

```sh
ls sessions/demo-001
cat sessions/demo-001/manifest.json
```

会话目录应该包含三个文件：

| 文件 | 作用 |
|---|---|
| `data_0000.mcap` | MCAP 数据文件 |
| `recording-config.json` | 启动参数和写入器版本快照 |
| `manifest.json` | 会话终态、文件状态、通道快照、统计和诊断 |

`manifest.json` 里重点看四个字段：

- `state` 应为 `finalized`。
- `statistics.accepted` 应为 3。
- `statistics.rejected` 应为 0。
- `durability.confirmation` 在 `Close` 模式下是 `not_requested`。

### 1.4 最佳实践

- 检查每个 `Status`、`SubmitResult` 和 `StopResult`。不要只看程序是否编译或文件是否存在。
- `start()` 只调用一次。`session_id` 用新的唯一值，目标目录不能已存在。
- 调用方复用 buffer 时用 `submit_copy()`，它在返回前复制载荷。
- 已经持有一个 `std::vector<std::byte>` 时用 `submit_owned()`，它只在成功时转移所有权。
- `stop()` 会等待排空队列。`stop_async()` 返回共享结果，适合在别的线程等待。
- 析构函数会执行停止并 join 写线程，但不要把它当成错误处理路径。显式调用 `stop()` 并检查结果。

### 练习

用新的 `session_id`，或者先删除旧的 `sessions/demo-001`。给会话加第二个通道，提交 2 条消息，确认 `manifest.json` 里有两个通道，`accepted` 为 5。

### 小结

核心 API 只有五个动作：`start`、`register_channel`、`submit_copy` 或 `submit_owned`、`stop`。所有失败都通过返回值表达。

---

## 第 2 章 会话产物与失败语义

### 本章目标

- 读懂 `StopResult` 的三组状态。
- 区分文件完成、持久化确认和停止原因。

### 2.1 会话产物

| 文件 | 什么时候出现 | 说明 |
|---|---|---|
| `data_0000.mcap` | 数据文件完成收尾时 | 录制的正式数据文件；失败会话也可能有，以 `manifest.json` 的 `files[].state` 为准 |
| `recording-config.json` | `start()` 成功后 | 启动参数和写入器版本快照 |
| `manifest.json` | 停止收尾后，尽力发布 | 会话终态和统计；部分故障可能没有清单 |
| `data_0000.timing.ndjson` | 通道需要逐消息时间证据时 | 时间旁路，逐行写；失败时可能是 `.partial` |

录制期间，数据文件和时间旁路使用 `.partial` 后缀。停止收尾时先排空队列，完成 MCAP，关闭时间旁路，再把 `.partial` 改名为正式文件，最后发布 `manifest.json`。

### 2.2 StopResult 的三组状态

```cpp
struct StopResult {
  FileState file_state = FileState::Unknown;
  DurabilityState durability_state = DurabilityState::NotRequested;
  StopReason reason = StopReason::Requested;
  Status error;

  bool ok() const noexcept { return error.ok(); }
};
```

- `file_state` 表示数据文件是否完整。`Finalized` 才是正式文件，`Partial` 表示只留下 `.partial`。
- `durability_state` 表示持久化请求的结果。`Close` 模式下恒为 `NotRequested`；`Confirmed` 才是可以依赖的持久化证明。
- `reason` 表示停止由谁触发。`Requested` 表示调用方主动停止；`NotStarted` 表示从未启动；`WriterFailure`、`TimingFailure`、`PublishFailure`、`StartFailure` 表示停止由相应故障引起。注意 `Sync` 的 `sync_file` 或 `sync_directory` 失败会让 `durability_state=Failed`，但 `reason` 仍可能是 `Requested`。判断停止是否成功要看 `error.ok()` 和 `durability_state`，不能只看 `reason`。

`ok()` 只表示没有错误。使用 `DurabilityMode::Sync` 时，还要单独检查 `durability_state == DurabilityState::Confirmed`。

### 2.3 持久化模式

`DurabilityMode::Close` 只关闭文件。`DurabilityMode::Sync` 额外同步数据、时间旁路、配置和清单临时文件，再同步会话目录和父目录。任何要求的同步失败都会让停止返回失败，即使 MCAP 结构完整。

生产环境需要确认掉电后的可恢复性时，用 `Sync`。只是本机调试或下游会重新读取文件时，`Close` 够用。

### 2.4 失败时保留什么

写入失败、时间旁路失败或清单发布失败时，录制器会自行收尾。失败会话保留已有文件，尽力发布失败清单。数据文件的状态取决于失败发生的位置。时间旁路失败或清单发布失败时，`data_0000.mcap` 可能已经是 finalized，只有时间旁路或清单是 partial；写入失败时数据文件可能只有 `.partial`。以 `manifest.json` 的 `files[].state` 和 `StopResult::file_state` 为准，不要用文件名判断会话是否成功。

进程被强制终止或磁盘写满时，可能只留下 `.partial` 和配置，甚至没有清单。

重试时用新的会话目录，保留原目录供追溯。不要覆盖旧会话。

### 最佳实践

- 先检查 `StopResult::ok()`，再检查 `file_state`。`file_state` 不是 `Finalized` 时，后面的读回结果都不可信。
- 需要持久化证明时检查 `durability_state`。文件存在不等于已经持久化。
- 把 `manifest.json` 作为会话终态来源。文件存在不能证明会话成功。
- 重试使用新目录。记录原目录路径，保留失败现场。

### 练习

运行 `ctest --test-dir build/core -R '^recorder_lifecycle$' --output-on-failure`。在 `tests/recorder_lifecycle_test.cpp` 里找到 `test_write_failure`，对照 `tests/fixtures/session-v1/02-partial` 看失败会话留下什么。

### 小结

成功会话和失败会话都靠清单表达终态。文件是否存在只是辅助信息。

---

## 第 3 章 队列、背压和诊断

### 本章目标

- 理解有界队列的计数方式。
- 知道 `QueueFull` 和 `submit_owned` 的边界。

### 3.1 queue_byte_limit

`RecorderOptions::queue_byte_limit` 是等待写入的载荷字节上限，默认 64 MiB。正在写入的消息不再计数。队列只统计载荷字节，`Item`、`std::deque` 节点和分配器开销都不计入。小消息很多时，进程内存会明显高于这个值。

写线程阻塞时，实测在 `queue_byte_limit=64 MiB` 下提交 500,000 条 4 字节消息，全部被接受，载荷只占约 1.9 MiB，进程 RSS 增长约 115 MiB。把 `queue_byte_limit` 当成载荷预算，不要当成进程内存上限。

会超出上限的提交立即返回 `SubmitError::QueueFull`。单条消息超过整个会话预算时，它也永远不会被这个录制器接受。

### 3.2 SubmitResult

```cpp
struct SubmitResult {
  SubmitError error = SubmitError::None;
  Status status;

  bool ok() const noexcept { return error == SubmitError::None; }
};
```

`QueueFull`、`Stopped` 和 `WriterFailed` 计入清单的 `rejected` 总数。`InvalidArgument` 是调用方错误，不计入源消息拒绝数。

### 3.3 submit_copy 与 submit_owned

`submit_copy()` 在返回前复制载荷。调用方可以立刻复用 buffer，适合从网络或 DDS 回调里提交。

`submit_owned()` 接收右值 `OwnedMessage`。只有结果被接受时才转移 `data` 的所有权；拒绝时调用方的 buffer 保持原样，可以重试。适合调用方已经持有一个 `std::vector<std::byte>` 并且不再需要它的场景。

### 3.4 诊断和统计

停止收尾会冻结计数器。之后的新提交即使被拒绝，也不再计数。

`manifest.json` 里重点看：

- `statistics.accepted`：被接受的提交数。
- `statistics.rejected`：被拒绝的提交数。
- `statistics.writer_processed`：写线程处理过的消息数。
- `statistics.finalized_messages`：最终写入数据文件的消息数。
- `diagnostics[]`：录制器记录的故障和警告。

### 最佳实践

- 按负载大小设置 `queue_byte_limit`。队列太大不能防止写线程落后，只会把内存压力推迟到更晚。
- 为 `QueueFull` 设计明确策略。降低采样率、丢弃低优先级 topic 或阻塞上游，都要在接入层决定。
- 不要重试一条已经超过整个队列预算的消息。它永远不会被接受。
- 监控 `rejected` 和 `diagnostics`。只看订阅端收到多少，不能发现核心侧的拒绝。
- 大载荷且调用方愿意转移所有权时用 `submit_owned()`。否则用 `submit_copy()`，先保证生命周期正确。

### 练习

用新的 `session_id`，或者先删除旧的 `sessions/demo-001`。把第 1 章 demo 的 `queue_byte_limit` 改成 16 字节，提交一条 32 字节消息。确认 `submit_copy()` 返回 `QueueFull`，并检查最终清单的 `rejected`。

### 小结

队列按字节限制，拒绝原因有分类。接 ROS 2 数据源时，QueueFull 往往说明写线程跟不上，不是队列参数太小。

---

## 第 4 章 插件运行时装配

### 本章目标

- 把 `Recorder`、`RecordingFlow` 和 `PluginRuntime` 装配起来。
- 理解 apply、activate 和关闭顺序。

### 4.1 对象图

```text
Recorder
  └─ CoreRecordingSink          把 Recorder 适配成 IRecordingSink
       └─ RecordingFlow         预检、启动、停止
            └─ RecordingFlowPlugin
                 └─ PluginRuntime
                      └─ 数据源插件
```

`Recorder` 负责记录。`RecordingFlow` 负责预检和启停编排。`PluginRuntime` 负责服务注册、依赖排序、生命周期和原生模块加载。

### 4.2 服务

宿主绑定 `IRecordingSink`。`RecordingFlowPlugin` 提供 `IMessageSink` 和 `IRecordingStatus`。数据源插件要求这两个服务，因此运行时先激活 flow，再激活数据源。

按装配约定，数据源只声明 `IMessageSink` 和 `IRecordingStatus`。`RecordingFlowPlugin` 只把 `IMessageSink` 形态提供给数据源，所以正常装配下数据源不能启动或停止核心。运行时不会做权限隔离。如果宿主把 `IRecordingSink` 也绑定成宿主服务，数据源可以在描述符里声明并取得它。不要把插件当安全边界。

### 4.3 生命周期

启动分两个阶段：

1. 所有选中的插件按依赖顺序 `apply()`。提供者声明的服务在任何依赖者 `apply()` 之前校验。
2. 所有插件按同一顺序 `activate()`。flow 先运行预检并启动核心，数据源在核心启动后才注册通道和开始生产。

关闭分四个阶段，按初始化逆序执行：

1. 所有 `stop` 动作停止生产。
2. 所有 `wait` 动作等待在途工作。
3. 所有 `finalize` 动作完成写入。
4. 所有 `cleanup` 动作释放资源，然后撤销服务注册。

flow 最后停核心，确保数据源已经把最后一批消息提交给核心。

### 4.4 装配代码

```cpp
auto recorder = std::make_shared<robot_mcap::Recorder>(recorder_options);
auto sink = std::make_shared<robot_mcap::CoreRecordingSink>(recorder);
auto flow = std::make_shared<robot_mcap::RecordingFlow>(
    robot_mcap::StartContext{parent_directory, required_free_bytes});

robot_mcap::PluginRuntime runtime;
runtime.bind_host_service<robot_mcap::IRecordingSink>(sink, "IRecordingSink");
runtime.add_plugin_factory("recording_flow",
                           robot_mcap::recording_flow_factory(flow));
runtime.add_plugin_factory("source", source_factory);
runtime.start({"source", "recording_flow"});
// ... 录制 ...
runtime.stop();
```

`runtime.start()` 的参数顺序不是依赖顺序。运行时自己解析依赖，所以 `source` 写在前面也能正常工作。

`recorder_options.parent_directory` 和 `StartContext.output_directory` 必须一致。`RecordingFlow::attach_sink()` 会按绝对路径和 `lexically_normal` 比较，不一致就拒绝绑定。

`required_free_bytes` 为 0 表示不检查磁盘空间。生产环境填一个真实阈值。

### 最佳实践

- 在 `runtime.start()` 之前绑定所有宿主服务并添加工厂。启动时统一校验依赖。
- 使用同一个绝对路径构造 `RecorderOptions` 和 `StartContext`。
- 生产环境设置真实的 `required_free_bytes`。写满磁盘会让会话失败。
- 不要在 flow 已经启动核心后再调用 `Recorder::start()`。
- 保持 `PluginRuntime` 活着，直到它使用的所有宿主服务销毁。第 6 章的 ROS 2 测试 `Fixture` 把 `runtime_` 声明在最后，保证它先销毁。

### 练习

运行 `ctest --test-dir build/core -R '^record_replay$' --output-on-failure`。在 `tests/record_replay_test.cpp:278` 找到 `record_with_runtime`，看 `:299-309` 的服务绑定顺序。

### 小结

运行时帮你处理依赖排序、预检和关闭屏障。你的责任是绑定正确的服务，对齐输出目录，并在启动前完成装配。

---

## 第 5 章 写一个 source 插件

### 本章目标

- 实现一个只依赖公共接口的数据源插件。
- 理解 apply 和 activate 的分工。

### 5.1 接口

```cpp
class IPlugin {
public:
  virtual ~IPlugin() = default;
  virtual PluginDescriptor describe() const = 0;
  virtual void apply(Context& context, Scope& scope) = 0;
  virtual Status activate() { return {}; }
};
```

`describe()` 声明插件 id 和依赖。`apply()` 取服务、注册清理动作。`activate()` 在核心已经录制后注册通道并开始生产。

### 5.2 最小实现

`tests/support/mock_source.hpp` 是一个完整示例。核心结构如下：

```cpp
class MockSourcePlugin final : public robot_mcap::IPlugin {
public:
  robot_mcap::PluginDescriptor describe() const override {
    robot_mcap::PluginDescriptor descriptor;
    descriptor.id = "mock.source";
    descriptor.requires = {
        robot_mcap::require_service<robot_mcap::IMessageSink>("IMessageSink"),
        robot_mcap::require_service<robot_mcap::IRecordingStatus>(
            "IRecordingStatus"),
    };
    return descriptor;
  }

  void apply(robot_mcap::Context& context, robot_mcap::Scope&) override {
    sink_ = context.require<robot_mcap::IMessageSink>();
    status_ = context.require<robot_mcap::IRecordingStatus>();
  }

  robot_mcap::Status activate() override {
    if (!status_->recording()) {
      return {"mock_activate", {}, "recording flow is not started"};
    }
    const robot_mcap::ChannelSpec spec{...};
    const auto registered = sink_->register_channel(spec, channel_);
    if (!registered.ok()) {
      return registered;
    }
    // 提交消息 ...
    return {};
  }

private:
  std::shared_ptr<robot_mcap::IMessageSink> sink_;
  std::shared_ptr<robot_mcap::IRecordingStatus> status_;
  robot_mcap::ChannelId channel_ = 0;
};
```

`describe()` 同时要求 `IMessageSink` 和 `IRecordingStatus`。后者是排序约束，保证运行时先激活 flow，再激活本插件。

`apply()` 只抓服务。`activate()` 才注册通道和提交消息。核心在 `apply()` 阶段还没启动，提前注册会失败。

### 5.3 错误处理和 Scope

`apply()` 和 `describe()` 用抛异常报告失败，运行时捕获并回滚。`activate()` 返回 `Status`。

创建线程、订阅或定时器时，用 `Scope` 登记关闭动作：

- `scope.on_stop()` 停止生产。
- `scope.on_wait()` 等待在途工作，例如 join 线程。
- `scope.on_finalize()` 完成剩余写入。
- `scope.on_cleanup()` 释放其余资源。

`scope.own(handle)` 接管服务注册句柄。丢弃句柄会立即撤销服务，导致提供者校验失败。

### 5.4 线程和载荷生命周期

数据源可以有生产线程。`submit_copy()` 是同步的，返回前复制载荷，所以 DDS buffer 或临时 buffer 不用活过调用。

`submit_owned()` 只在成功时转移所有权。被拒绝时调用方仍然拥有 `data`。

单线程 executor 可以保证回调串行。多线程生产时，`IMessageSink` 的调用是线程安全的，但插件自己的状态要用锁或原子保护。

### 最佳实践

- 在 `activate()` 里先检查 `status_->recording()`。核心没启动时直接返回错误。
- 不要在 `apply()` 里注册通道或提交消息。
- 提交失败要处理。`QueueFull` 可以降级或丢弃；`Stopped` 和 `WriterFailed` 说明核心已经停止接收，继续提交没有意义。
- 线程和订阅放进 `Scope`，不要在插件析构里依赖调用顺序。
- 不要保存 `MessageView` 里的 data 指针。它只在调用期间有效。

### 练习

把 `tests/support/mock_source.hpp` 的 `submit_owned` 路径改成 `submit_copy`，运行 `record_replay`，确认读回结果不变。

### 小结

source 插件只做三件事：声明依赖、在 activate 后注册通道、提交消息。核心的启停由 flow 负责。

---

## 第 6 章 接入 ROS 2

### 本章目标

- 在 Jazzy 环境里接一条真实 ROS 2 录制链路。
- 写出 `metadata.yaml`，用 rosbag2 工具和独立订阅端验证。

### 6.1 环境与构建

在 WSL Ubuntu 24.04 Jazzy 里执行：

```sh
source /opt/ros/jazzy/setup.bash
cd /mnt/d/dev/robot-mcap
cmake -S . -B build/jazzy -DBUILD_TESTING=ON -DROBOT_MCAP_WITH_ROS2=ON
cmake --build build/jazzy
ctest --test-dir build/jazzy -R '^ros2_record_replay$' --output-on-failure
```

预期结果：`ros2_record_replay` 通过。

README 写的是 Jazzy。`plugins/ros2_jazzy/CMakeLists.txt:23-26` 已经有 Humble 分支。`docs/reports/2026-11-30-humble-comparison.md` 记录 Humble 环境 ctest 5/5 通过，包括 `ros2 bag info/play` 和独立订阅端载荷核对。本文写作时在当前机器上复跑了 Jazzy 的 `ros2_record_replay`，1/1 通过。后续代码改动后，Humble 和 Jazzy 都要复跑同一个测试。

原生模块必须和宿主用同一套工具链和头文件。`PluginRuntime::load_plugin_module()` 只校验 ABI 版本和入口点，不会检测工具链或头文件是否匹配；不匹配的模块可能加载后在运行时崩溃。

### 6.2 宿主装配

完整示例在 `tests/ros2_jazzy/record_replay_test.cpp:132` 的 `Fixture`。独立宿主在创建 `PluginRuntime` 和插件节点之前调用 `rclcpp::init(0, nullptr)` 或 `rclcpp::init(argc, argv)`，停止后调用 `rclcpp::shutdown()`。测试的 `main` 在 `tests/ros2_jazzy/record_replay_test.cpp:548` 用的是 `rclcpp::init(0, nullptr)`；`Fixture` 本身假设 ROS 已经初始化。`examples/04_ros2_record.cpp` 也使用同样形式。核心顺序如下：

```cpp
auto recorder = std::make_shared<robot_mcap::Recorder>(recorder_options);
auto sink = std::make_shared<robot_mcap::CoreRecordingSink>(recorder);
auto flow = std::make_shared<robot_mcap::RecordingFlow>(
    robot_mcap::StartContext{parent_directory, required_free_bytes});
auto runtime = std::make_unique<robot_mcap::PluginRuntime>();

runtime->bind_host_service<robot_mcap::IRecordingSink>(sink, "IRecordingSink");
runtime->bind_host_service<robot_mcap::ros2::IRos2SourceConfig>(
    config, "IRos2SourceConfig");
runtime->bind_host_service<robot_mcap::ros2::IRos2Diagnostics>(
    diagnostics, "IRos2Diagnostics");
runtime->bind_host_service<robot_mcap::ros2::IRos2SourceStats>(
    stats, "IRos2SourceStats");
runtime->add_plugin_factory("recording_flow",
                            robot_mcap::recording_flow_factory(flow));
runtime->load_plugin_module(module_path);
runtime->start({"ros2_source", "recording_flow"});
// ... 录制 ...
runtime->stop();
robot_mcap::ros2::Ros2MetadataWriter{}.write(
    session_directory, source_options, *diagnostics);
```

`config` 是 `IRos2SourceConfig` 的自定义实现，返回 `const Ros2SourceOptions&`。测试里的 `ConfigHolder` 可以照抄。

`runtime->start()` 的参数顺序不是依赖顺序。flow 先 apply 并提供 `IMessageSink` 和 `IRecordingStatus`，先 activate 让核心开始录制，之后 `ros2_source` 才能注册通道和订阅。

### 6.3 topic 配置

```cpp
struct Ros2TopicOption {
  std::string topic;
  std::string type;
  bool required = false;
  bool allow_late = false;
  Ros2Qos qos;
};
```

- `topic` 是 ROS topic 全名。
- `type` 是完整的 `pkg/msg/Type`，例如 `sensor_msgs/msg/Image`。
- `required=true` 表示启动时必须存在，类型也必须匹配。缺失或类型冲突都会让预检失败，会话不会创建。
- `allow_late` 只对 required topic 有意义，允许它在录制开始后出现。
- `qos` 是订阅 QoS。

配置列表自己去重。适配层不去重，重复项会录两遍。这是审查报告 F-08。

可选 topic 类型不匹配时，适配层跳过该 topic 并记 `ros2_topic_type_conflict` 诊断。required topic 类型不匹配时，预检直接失败，会话不会创建，也不会产生这条诊断。两种情况都不会用错误的 Schema 订阅。

### 6.4 QoS

`Ros2Qos` 的默认值：

```cpp
struct Ros2Qos {
  int depth = 10;
  bool reliable = true;
  bool transient_local = false;
};
```

默认是 depth 10、reliable、volatile，和 rclcpp 订阅默认值一致。同一份配置既创建订阅，也原样写入 `metadata.yaml` 的 `offered_qos_profiles`。

可靠订阅收不到 best-effort 发布端的数据。适配层不检查发布端 QoS 兼容性，`ros2_source.cpp:165` 明确写了这一点。表现是一条消息都收不到，日志里没有对应错误。

best-effort topic 要显式配置：

```cpp
options.topics.push_back(
    {"/camera/image", "sensor_msgs/msg/Image", true, false,
     robot_mcap::ros2::Ros2Qos{5, false, false}});
```

验证记录显示，高负载下 best-effort 在这个画像里几乎录不到相机和雷达大消息。大消息优先用 reliable，或者先降分辨率、点数或速率。

自己写集成测试时，发布前等 `get_subscription_count() > 0`。普通 publisher 不保留历史消息，发现前发出的消息会直接丢失。

### 6.5 schema

适配层从 ament 安装目录读取 `.msg` 定义并递归展开依赖。没有 `.msg` 时回退单文件 `.idl`。

当前有四个已知缺口，来自审查报告：

- F-01：拼接的 `ros2msg` 缺少每段定义前的 `MSG: <pkg>/<Type>` 行。
- F-02：含 `=` 的行一律跳过，误伤 `Type[<=N]` 有界序列字段。
- F-03：合法的空消息定义被判为不可用。
- F-04：`.idl` 回退数据被标成 `ros2msg`。

`ros2 bag play` 使用本机 typesupport，不依赖 MCAP 里的 schema 文本，所以它通过不代表 schema 兼容。用自定义消息或外部读取器前，先用 Foxglove 或 MCAP CLI 做一次外部解码。需要修的话，直接接入 `rosbag2_cpp::LocalMessageDefinitionSource`，不要继续手写展开。

### 6.6 停止与 metadata

先 `runtime.stop()`。运行时会按 stop、wait、finalize、cleanup 的顺序关闭，flow 最后停核心。

然后调用一次 `Ros2MetadataWriter::write()`：

```cpp
robot_mcap::ros2::Ros2MetadataWriter writer;
const auto status = writer.write(session_directory, source_options,
                                 *diagnostics);
```

它读取终态清单和 MCAP，写 `metadata.yaml`，再以临时文件加重命名的方式改写 `manifest.json` 的 `ros2_replay` 和诊断。

不调用这一步，默认的 `ros2 bag info` 和 `ros2 bag play` 找不到 `metadata.yaml`，会报错；`ros2 bag info -s mcap <data_0000.mcap>` 仍能直接读原始 MCAP。两个命令在失败时也可能返回退出码 0，不能只看退出码。这个 writer 不是幂等的，重试会重复追加诊断，一次会话只调一次。

`metadata.yaml` 本身不是原子发布。`ros2_metadata.cpp:328` 说明 `MetadataIo::write_metadata` 返回 void，Close 模式下普通 I/O 错误不会被发现。Sync 模式下后续 `fsync` 只打开已有文件并同步，能发现文件缺失或无法打开，不能发现 `write_metadata` 静默写失败。如果目标文件已经存在且可读，`fsync` 会成功，writer 仍会把 `ros2_replay` 标成 `ready`。

生产环境不要只看 writer 的 `Status` 和 manifest 的 `ros2_replay.state`。还要检查 `metadata.yaml` 存在、非空、可解析，最好用 `ros2 bag info` 或 rosbag2 的 metadata API 读一遍。需要持久化保证时再用 `DurabilityMode::Sync`，并检查 `StopResult`。Windows 上 `DurabilityMode::Sync` 恒定失败，非 Windows 才适用。

### 6.7 验证

至少做三层验证：

1. 用 `ros2 bag info` 检查 storage、topic、类型和计数。
2. 用 `ros2 bag play` 加独立订阅端检查消息值和数量。
3. 用 Foxglove 或 MCAP CLI 做一次外部解码，检查 schema 和 Channel 元数据。

`ros2 bag info` 和 `ros2 bag play` 的退出码在失败时也可能是 0；验证要看输出字段和订阅端断言，不看退出码。

测试 `tests/ros2_jazzy/record_replay_test.cpp` 覆盖前两层。它用真实发布者和订阅者，检查 schema 展开、必需 topic 缺失、迟到 topic、类型冲突、QoS 映射、metadata 写入失败、`ros2 bag info`、`ros2 bag play` 和独立订阅端。

### 最佳实践

- 启动录制器后再启动发布者，或者用 `required` 和 `allow_late` 处理发现顺序。
- 大消息用 reliable QoS。best-effort 在高负载下会丢帧，适配层不会警告。
- 配置列表自己去重，类型字符串写完整。
- 停止后一定调用 `Ros2MetadataWriter::write()`，检查返回的 `Status`。
- 看 manifest 的 `statistics.rejected` 和 `diagnostics[]`。非 QueueFull 的提交失败不会进适配层诊断。
- 用 `DurabilityMode::Sync` 并检查 `durability_state`。
- 自定义消息先用外部读取器验证 schema，再上线。

### 练习

运行 `ros2_record_replay`，打开生成的会话目录，读 `manifest.json` 的 `ros2_replay` 和 `metadata.yaml` 的 topic 计数。再用 `ros2 bag info` 对照一遍。

### 小结

ROS 2 接入分四步：装配运行时、配置 topic 和 QoS、停止后写 metadata、用官方工具和外部读取器验证。

---

## 第 7 章 已知限制

### 本章目标

- 知道当前实现不覆盖什么。
- 在上线前把限制变成明确的决策。

### 7.1 适配层限制

README 把当前实现定义为 adapter-only：

- MCAP header profile 为空。
- Channel 里没有 QoS 和类型哈希。QoS 写在 `metadata.yaml` 的 `offered_qos_profiles`；类型哈希为空，MCAP 和 `metadata.yaml` 都没有。
- 没有嵌入式 rosbag2 Metadata 记录。
- 没有压缩和分卷。
- `.idl` 只做单文件回退，不展开 `#include` 依赖。

下游要求 MCAP ROS 2 profile 时，按调研文档 P0 给核心补 `FileOptions.profile` 和 `ChannelSpec.metadata`。下游要求嵌入式 rosbag2 Metadata 记录时，这两个字段不够，还需要核心暴露写 MCAP `Metadata` 记录的能力，按调研文档 P0/P1 单独做。不想做这些改造就用 rosbag2。

### 7.2 审查报告里的开放问题

`docs/reviews/2026-11-13-v1-code-review.md` 列出 15 条发现。`TODO/2026-11-29-custom-recorder-value.md` 说 F-01 到 F-13 仍然成立。当前代码里仍能找到明确证据的有：

- F-01 到 F-04：schema 格式与 rosbag2 规范不一致。
- F-05：Close 和 Sync 都可能静默忽略 `metadata.yaml` 写入失败；Sync 的 `fsync` 只能发现文件缺失或无法打开，不能证明写入成功。
- F-06：manifest 文件路径未做边界校验。
- F-08：重复 topic 配置导致重复录制。
- F-10：预检不检查发布端 QoS。
- F-11：先注册 channel 再创建订阅，订阅失败会留下空通道。
- F-12：重试 metadata 写入会重复追加诊断。
- F-13：发现定时器长期空转。

接自定义消息或生产环境前，先读审查报告第 3 节和第 6 节的修复优先级。

### 7.3 核心限制

- 单文件 MCAP，没有压缩和分卷。
- 没有 CLI。
- 没有实现 rosbag2 storage plugin，`ros2 bag record` 不会调用它。
- 非 QueueFull 的 source 提交失败会被静默丢弃。`Stopped` 和 `WriterFailed` 计入 `rejected`，`InvalidArgument` 不计入；适配层不写这些失败的诊断。
- Windows 原生构建没有验证。WSL 是验证环境。Windows 上 `DurabilityMode::Sync` 恒定失败。
- 平台和 DDS 实现矩阵没有覆盖。`docs/validation/v1.md` 覆盖 WSL Ubuntu 22.04 的核心测试和 WSL Jazzy 的 ROS 测试；`docs/reports/2026-11-30-humble-comparison.md` 覆盖 Humble 的全链路录制对照，ctest 5/5 通过。Windows、CycloneDDS 和 arm64 没有覆盖。

### 7.4 平台和工具链

- 原生模块必须和宿主同工具链、同头文件。跨编译器或跨标准库加载可能崩溃。
- ROS 2 测试里的 `Fixture` 把 `runtime_` 声明在最后，保证它先于宿主服务销毁。生产代码要照做。
- 这个工作区的 Windows `core.autocrlf` 是 true，WSL 侧没有设置。WSL 里的 `git status` 因此会显示大量整文件改动。提交统一在 Windows 侧做，或者在 WSL 里设置 `core.autocrlf`。

### 最佳实践

- 把限制写成上线检查项，不要靠口头约定。
- 需要 MCAP ROS 2 profile 时，先补核心字段，不要在适配层伪造。
- 自定义消息先用外部读取器验证，再决定是否依赖当前 schema 展开。
- 需要 rosbag2 生态的压缩、分卷和 CLI 时，直接用 rosbag2。

### 小结

当前项目适合“ROS 无关核心加会话契约”的场景。它不是 rosbag2 的完整替代品。

---

## 第 8 章 上线检查清单

### 使用前

- [ ] 确认需求不是“只录 ROS 2 bag”。如果只是这个需求，选 rosbag2。
- [ ] 确认团队愿意维护第二套录制栈。
- [ ] 确认下游需要 manifest、时间旁路或确定性失败语义。

### 构建与测试

- [ ] 核心测试 4/4 通过。
- [ ] Jazzy 的 `ros2_record_replay` 通过。
- [ ] Humble 环境如果使用，先跑同一个测试。
- [ ] 宿主和原生模块使用同一工具链和头文件。

### 核心配置

- [ ] `session_id` 唯一，目标目录不存在。
- [ ] `queue_byte_limit` 按负载设置。
- [ ] `required_free_bytes` 设置真实阈值。
- [ ] `RecorderOptions.parent_directory` 和 `StartContext.output_directory` 一致。
- [ ] 需要持久化证明时使用 `DurabilityMode::Sync`；Windows 上这个模式恒定失败。
- [ ] 检查每个 `Status`、`SubmitResult` 和 `StopResult`。

### ROS 2 配置

- [ ] topic 列表已去重。
- [ ] `type` 是完整的 `pkg/msg/Type`。
- [ ] 必需 topic 设置 `required=true`。
- [ ] 迟到 topic 设置 `allow_late=true`。
- [ ] 大消息使用 reliable QoS，或者确认 best-effort 的丢帧可接受。
- [ ] best-effort topic 显式配置 `Ros2Qos{depth, false, false}`。
- [ ] 集成测试在发布前等待订阅匹配。

### 收尾与验证

- [ ] `runtime.stop()` 返回成功。
- [ ] `Ros2MetadataWriter::write()` 只调用一次，并检查返回的 `Status`。
- [ ] `manifest.json` 的 `ros2_replay.state` 是 `ready`。
- [ ] `metadata.yaml` 存在、非空、可解析。
- [ ] `statistics.rejected` 在预期范围内。
- [ ] `diagnostics[]` 没有未解释的错误。
- [ ] `ros2 bag info` 输出包含预期的 storage、topic、类型和计数。
- [ ] `ros2 bag play` 后独立订阅端收到预期的消息值和数量。
- [ ] 不要只看 `ros2 bag` 的退出码；失败时它也可能是 0。
- [ ] 自定义消息用 Foxglove 或 MCAP CLI 做过外部解码。
- [ ] 失败会话保留原目录，重试使用新目录。

---

## 第 9 章 练习

每次运行 demo 前用新的 `session_id`，或者删除旧的 `sessions/demo-001`。

1. 给第 1 章的 demo 加第二个通道，提交 2 条消息，确认 `manifest.json` 里有两个通道。
2. 把 `queue_byte_limit` 改成 16 字节，提交一条 32 字节消息，确认返回 `QueueFull`，并检查 `rejected`。
3. 运行 `recorder_lifecycle`，找到 `test_write_failure`，对照 `tests/fixtures/session-v1/02-partial` 看失败会话留下什么。
4. 把 `tests/support/mock_source.hpp` 的 `submit_owned` 路径改成 `submit_copy`，运行 `record_replay`，确认读回结果不变。
5. 运行 `ros2_record_replay`，打开生成的会话目录，读 `manifest.json` 和 `metadata.yaml`，再用 `ros2 bag info` 对照。
6. 用一个自定义消息类型录一条会话，用 Foxglove 或 MCAP CLI 解码，检查 schema 是否完整。如果失败，记录它对应第 7 章的哪条限制。

---

## 附录 A 文件地图

| 文件 | 用途 |
|---|---|
| `include/robot_mcap/types.hpp` | 公共值类型：`Status`、`ChannelSpec`、`MessageView` |
| `include/robot_mcap/recorder.hpp` | `Recorder`、`RecorderOptions`、`StopResult` |
| `include/robot_mcap/recording_flow.hpp` | `RecordingFlow`、`IMessageSink`、`IRecordingSink` |
| `include/robot_mcap/plugin_runtime.hpp` | `PluginRuntime`、`IPlugin`、`Scope`、`Context` |
| `include/robot_mcap/io.hpp` | `FileSystem`、`OutputSink` 接缝 |
| `include/robot_mcap/mcap_file.hpp` | MCAP 写入器适配 |
| `src/recorder/` | 队列、写线程、停止协议 |
| `src/session/` | 会话目录、清单、时间旁路 |
| `src/recording_flow/` | 预检和启停编排 |
| `src/plugin_runtime/` | 服务注册、依赖排序、生命周期 |
| `plugins/ros2_jazzy/` | ROS 2 适配层和 source 模块 |
| `tests/record_replay_test.cpp` | 核心端到端示例 |
| `tests/support/mock_source.hpp` | 最小 source 插件示例 |
| `tests/ros2_jazzy/record_replay_test.cpp` | ROS 2 主机装配示例 |
| `docs/contracts/session-v1.md` | 落盘契约 |
| `docs/architecture/module-layout.md` | 模块边界和调用链 |
| `docs/validation/v1.md` | 测试矩阵和未覆盖项 |
| `docs/research/2026-11-11-ros2-writer-comparison.md` | ROS 2 差距和改造建议 |
| `docs/reviews/2026-11-13-v1-code-review.md` | 适配层审查发现 |

## 附录 B 参考资料

- [README](../../README.md)
- [会话落盘契约 v1](../contracts/session-v1.md)
- [模块布局](../architecture/module-layout.md)
- [v1 验证记录](../validation/v1.md)
- [性能 benchmark 报告](../reports/2026-11-29-benchmark.md)
- [Humble 录制对照](../reports/2026-11-30-humble-comparison.md)
- [ROS 2 写入器调研](../research/2026-11-11-ros2-writer-comparison.md)
- [v1 代码审查](../reviews/2026-11-13-v1-code-review.md)
- [自研录制器与 rosbag2 的取舍](../../TODO/2026-11-29-custom-recorder-value.md)
- [分章节 C++ 教程](modern-cpp-robot-mcap.md)

---

**怎么用这份教程**：先做第 0 章的选择。需要核心录制，走第 1 到 3 章。需要插件装配，走第 4 到 5 章。需要 ROS 2，走第 6 章。上线前逐项过第 8 章。遇到和文档不一致的地方，以测试和当前代码为准，并更新本文。
