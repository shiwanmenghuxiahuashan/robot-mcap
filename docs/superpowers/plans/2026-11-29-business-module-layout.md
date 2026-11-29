# robot-mcap 业务化模块布局与验证基线计划

状态　2026-11-29，已实施。R1 到 R6 已在 `main` 工作区完成，改动已 stage 未提交；测试 4/4 通过，benchmark 基线已记录。下面的勾选框保留为原始实施清单，验收证据见 [docs/validation/v1.md](../../validation/v1.md)。
目标　分三块交付。第一，把 `src/` 从 DDD 层目录改为按业务能力命名的模块目录。第二，增加核心录制/重放 mock 测试，证明不依赖 ROS 也能产出可读回的会话。第三，增加可复现的核心 benchmark，记录吞吐、提交延迟和停止耗时基线。库行为、v1 文件格式、公共 API 不变。
范围　`src/` 目录与私有 include、`CMakeLists.txt`、`tests/` 的共享测试支撑与新增集成测试、`benchmarks/`、README 与架构/验证文档。
非目标　新增或修改公共 API；改变录制、插件、会话格式行为；拆分 CMake 目标；改动 `plugins/ros2_jazzy` 的源文件；ROS 2 与 rosbag2 的对比基准（后续已补，见 5.4）。

## 0. 结论

- 顶层目录只保留业务能力名：`session`、`recorder`、`recording_flow`、`plugin_runtime`，以及三个技术支撑模块 `common`、`io`、`mcap`。不再出现 `domain`、`application`、`infrastructure`、`adapters`。
- 公共头与实现目录一一对应。`recorder.hpp` 的实现就在 `src/recorder/`，`plugin_runtime.hpp` 的实现就在 `src/plugin_runtime/`。
- 最小改动是移动文件并更新 include/CMake。不新增抽象、facade、兼容层或每模块 CMake 目标。
- 六个 PR 依次落地。R1 到 R3 只移动文件。R4 增加共享测试支撑、mock 数据源和 `record_replay` 集成测试。R5 增加核心 benchmark。R6 更新文档。
- R1 到 R3 每步构建通过，现有三组测试全绿。R4 之后多一组 `record_replay`，共四组。R5 只在 Release 构建下运行，不作为 CTest 门槛。
- 本次基线（2026-11-29，WSL Ubuntu，`build/core`）：`mcap_roundtrip`、`recorder_lifecycle`、`plugin_runtime` 3/3 通过，ctest 总耗时 1.28 秒。ROS 2 Jazzy 测试未在本次基线运行。

## 1. 为什么层目录不对

要检验的前提是“DDD 分层必须落成 `domain/application/infrastructure` 目录”。把它放到这个代码库里验证：

- 5,588 行生产代码（`src` + `include` + `plugins`），7 个模块（4 个业务能力加 3 个技术支撑），每个模块只有一个实现。层目录没有带来第二个实现或可替换边界。
- 一个业务概念被拆到多个目录。例如录制器横跨 `recording/domain/message_rules`、`recording/application/recorder*`、`recording/application/recorder_writer`，读者要跳三次才能看完一次录制的写入路径。
- `domain`、`application`、`infrastructure` 是依赖方向的标签，不是业务语言。读者从目录名看不出“这里记录一次会话”或“这里发布会话文件”。
- 依赖方向本身是对的，需要保留。它应由模块名和 include 规则表达，而不是由目录标签表达。

把前提反过来：按业务能力分包。一次会话、一个录制器、一条录制流程、一个插件宿主各自一个目录。层目录删掉，依赖方向保留。

## 2. 目标目录

```text
src/
  common/                     # 纯工具，不含项目内依赖
    sha256.hpp
    sha256.cpp
    text.hpp
    text.cpp

  io/                         # 操作系统文件边界
    io.cpp                    # FileSystem / OutputSink / write_file / sha256_hex 包装

  mcap/                       # MCAP 格式适配
    mcap_file.cpp             # 公共 McapFile 的实现
    mcap_vendor.cpp           # 上游 MCAP 头与版本隔离
    writer_version.hpp        # 私有头，避免占用上游 mcap/ 命名空间

  session/                    # 一次会话的磁盘契约与发布
    manifest.hpp              # 持久化数据形状
    documents.hpp             # 纯文本渲染声明
    documents.cpp             # 配置快照、清单、时间旁路
    session_artifacts.hpp     # 目录、临时文件、发布顺序
    session_artifacts.cpp

  recorder/                   # 录制核心：一次录制 = 一个 Recorder
    recorder_impl.hpp         # 控制路径与写入路径共享状态
    recorder.cpp              # 公开 API、启动、注册、提交、停止
    recorder_writer.cpp       # 队列、写线程、失败记录、收尾
    message_rules.hpp         # 纯校验与时间证据判定
    message_rules.cpp

  recording_flow/             # 录制流程：预检、启停编排、插件接入
    recording_flow.cpp        # 预检、启动、停止
    prechecks.hpp             # 预检注册表与内置检查
    prechecks.cpp
    recording_flow_plugin.cpp # 把 RecordingFlow 接入 PluginRuntime

  plugin_runtime/             # 插件宿主：解析、服务、生命周期、原生模块
    plugin_runtime.cpp        # 运行时编排
    dependency_resolution.hpp
    dependency_resolution.cpp
    descriptor_rules.hpp
    descriptor_rules.cpp
    service_registry.hpp
    service_registry.cpp
    scope.cpp                 # RegistrationHandle 与 Scope
    context.cpp               # 插件装配视图
    native_module.hpp
    native_module.cpp
```

公共头与实现的对应关系：

| 公共头 / 契约 | 实现目录 | 说明 |
|---|---|---|
| `include/robot_mcap/types.hpp` | 无 | 共享值类型，header-only |
| `include/robot_mcap/io.hpp` | `src/io/` | 平台文件边界 |
| `include/robot_mcap/mcap_file.hpp` | `src/mcap/` | MCAP 写入适配 |
| `include/robot_mcap/recorder.hpp` | `src/recorder/` | 录制核心 |
| `include/robot_mcap/recording_flow.hpp` | `src/recording_flow/` | 预检与启停编排 |
| `include/robot_mcap/plugin_runtime.hpp` | `src/plugin_runtime/` | 插件宿主 |
| `docs/contracts/session-v1.md` | `src/session/` | 磁盘契约的实现 |

R3 完成后的构建清单：

```cmake
add_library(robot_mcap STATIC
  src/common/sha256.cpp
  src/common/text.cpp
  src/io/io.cpp
  src/mcap/mcap_file.cpp
  src/mcap/mcap_vendor.cpp
  src/session/documents.cpp
  src/session/session_artifacts.cpp
  src/recorder/message_rules.cpp
  src/recorder/recorder.cpp
  src/recorder/recorder_writer.cpp
  src/recording_flow/prechecks.cpp
  src/recording_flow/recording_flow.cpp
  src/recording_flow/recording_flow_plugin.cpp
  src/plugin_runtime/context.cpp
  src/plugin_runtime/dependency_resolution.cpp
  src/plugin_runtime/descriptor_rules.cpp
  src/plugin_runtime/native_module.cpp
  src/plugin_runtime/plugin_runtime.cpp
  src/plugin_runtime/scope.cpp
  src/plugin_runtime/service_registry.cpp
)
target_include_directories(robot_mcap PUBLIC include PRIVATE src)
```

验证与基准产物：

```text
tests/
  support/
    session_reader.hpp        # 共享的 MCAP 读回结构与 read_messages
    mock_source.hpp           # 确定性 mock 数据源插件
  record_replay_test.cpp      # 录制 -> 读回 -> 重放 -> 再读回

benchmarks/
  core_bench.cpp              # 吞吐、提交延迟、停止耗时、重放读吞吐
  README.md                   # 环境、参数、指标口径、基线结果、限流点
```

`tests/support/` 只包含公共头和上游 MCAP reader，不包含 `src/` 私有头。

## 3. 模块契约

| 模块 | 负责 | 可以包含 | 禁止包含 |
|---|---|---|---|
| `common` | SHA-256、UTF-8 校验 | 标准库 | 任何项目内头 |
| `io` | 原生 `FileSystem`、`OutputSink`、文件写入、`sha256_hex` 包装 | 公共 `types`/`io`、`common` | `mcap`、`session`、`recorder`、`recording_flow`、`plugin_runtime` |
| `mcap` | 上游 MCAP 写入器适配、版本号 | 公共 `types`/`io`/`mcap_file`、`mcap/*`、`common` | `session`、`recorder`、`recording_flow`、`plugin_runtime` |
| `session` | 会话目录、配置快照、清单、时间旁路、发布顺序 | 公共 `types`/`io`、`session/*`、`common` | `mcap`、`recorder`、`recording_flow`、`plugin_runtime` |
| `recorder` | 录制状态机、有界队列、写线程、停止协议、消息规则 | 公共 `recorder`/`types`/`io`、`session/*`、`mcap/*`、`common`、`recorder/*` | `recording_flow`、`plugin_runtime` |
| `recording_flow` | 预检注册与执行、录制启停编排、插件形态 | 公共 `recording_flow`/`recorder`/`plugin_runtime`、`recording_flow/*` | `recorder`、`session`、`mcap`、`plugin_runtime` 的私有头 |
| `plugin_runtime` | 服务表、描述符校验、依赖排序、生命周期、原生模块 | 公共 `plugin_runtime`/`types`、`plugin_runtime/*` | `recorder`、`session`、`mcap`、`recording_flow` |
| `plugins/ros2_jazzy` | ROS 2 数据源与回放适配 | 仅公共头与本插件目录 | `src/` 下的私有头 |

依赖图：

箭头从依赖方指向被依赖方：

```text
recorder        ──> session, mcap, common
recording_flow  ──> recorder, plugin_runtime
session         ──> common
mcap            ──> common
io              ──> common
plugin_runtime  ──> 公共类型，无私有模块依赖
```

`recording_flow` 是唯一的组合点，它同时依赖 `recorder` 和 `plugin_runtime`。`plugin_runtime` 不认识录制、会话或 MCAP。`common` 是被 io、mcap、session、recorder 共享的私有模块；`mcap/writer_version.hpp` 只被 recorder 跨模块包含。

依赖检查（R3 完成后运行，期望七行都无输出）：

```sh
! grep -rn '#include "recorder/' src/session src/mcap src/io src/common src/recording_flow src/plugin_runtime
! grep -rn '#include "session/' src/mcap src/io src/common src/recording_flow src/plugin_runtime
! grep -rn '#include "recording_flow/' src/recorder src/session src/mcap src/io src/common src/plugin_runtime
! grep -rn '#include "plugin_runtime/' src/recorder src/session src/mcap src/io src/common src/recording_flow
! grep -rn '#include "mcap/' src/session src/io src/common src/recording_flow src/plugin_runtime
! grep -rn '#include "common/' src/recording_flow src/plugin_runtime
! grep -rn '#include "' src/common | grep -v '"common/'
```

## 4. Happy path 调用链

公共入口不新增。`Recorder`、`RecordingFlow` 和 `PluginRuntime` 已经是现有入口。重构只让入口和实现同目录，读者不用在层目录之间跳转。

直接录制：

```text
host
└─ Recorder::start()                         [recorder]
   ├─ message_rules: 校验 session_id/选项      [recorder]
   ├─ SessionArtifacts::create()              [session]
   └─ McapFile::open()                        [mcap]
└─ register_channel() / submit_copy/owned()   [recorder]
└─ stop()
   └─ 写线程
      ├─ McapFile::write()/finish()           [mcap]
      ├─ SessionArtifacts::finalize_data/timing [session]
      └─ SessionArtifacts::publish_manifest() [session]
```

插件装配：

```text
host
└─ PluginRuntime::start({ids})                [plugin_runtime]
   ├─ resolve_start_order()                   [plugin_runtime]
   ├─ apply 全部插件
   │  ├─ RecordingFlowPlugin::apply()         [recording_flow]
   │  │  └─ flow.attach_sink(sink)
   │  └─ ros2_source::apply()                 [plugins/ros2_jazzy]
   └─ activate 全部插件
      ├─ RecordingFlowPlugin::activate()
      │  └─ RecordingFlow::start()
      │     ├─ prechecks.run_all()            [recording_flow]
      │     └─ Recorder::start()              [recorder]
      └─ ros2_source::activate() -> submit_*  [plugins/ros2_jazzy]
└─ PluginRuntime::stop()
   ├─ stop 全部 -> wait 全部
   ├─ finalize 全部 -> RecordingFlow::stop() -> Recorder::stop()
   └─ release 全部
```

代码约定：

1. 每个模块只有一个公共入口头；私有头留在模块目录内，用 `模块/文件.hpp` 形式包含。
2. 编排函数按 happy path 自上而下书写；失败在边界返回 `Status`，不把错误处理散进正常路径。
3. 校验留在公共 API 边界，内部类型直接信任，不重复校验。
4. 不新增 `RecordingHost` 之类的 facade。它只省 5 行装配，却引入新的所有权与生命周期表面。等宿主重复装配达到第三处再考虑。
5. 不把公共头移进子目录。6 个头文件的扁平 include 路径已经是稳定契约，移动只增加迁移成本。

## 5. 录制/重放验证与 benchmark

### 5.1 Mock 数据源

`tests/support/mock_source.hpp` 提供一个可被 `PluginRuntime` 装配的确定性数据源，只使用公共插件接口。

```cpp
struct MockSourceConfig {
  std::string plugin_id = "mock.source";
  std::string topic = "/mock/telemetry";
  std::string message_encoding = "cdr";
  std::optional<SchemaSpec> schema;
  std::uint32_t message_count = 2048;
  std::size_t payload_size = 128;
  std::uint64_t start_log_time_ns = 1'000'000'000;
  std::uint64_t log_time_step_ns = 1'000'000;
  std::uint64_t publish_time_offset_ns = 7;
  std::uint32_t sequence_stride = 3;
  std::uint32_t sequence_offset = 7;
  robot_mcap::PublishTimePolicy publish_time_policy =
      robot_mcap::PublishTimePolicy::PerMessage;
  bool submit_owned = true;
};

class MockSourcePlugin final : public robot_mcap::IPlugin { ... };
```

- `describe()` 声明依赖 `IMessageSink` 和 `IRecordingStatus`，所以 flow 必须先 apply、先 activate。
- `activate()` 先检查 `recording()`，再注册通道，然后同步提交 `message_count` 条消息。任何提交失败都返回 `Status`，由运行时回滚。
- 载荷前 4 字节是 wire sequence 的小端编码，其余字节是固定模式。wire sequence 是 `sequence_offset + index * sequence_stride`，非连续，能发现“按写入顺序重新编号”的实现错误。log time 是 `start_log_time_ns + index * log_time_step_ns`，publish time 是 log time 加 `publish_time_offset_ns`，两者不相等，能发现 publish time 丢失或被换成 log time。
- 测试侧用独立公式生成期望载荷和时间戳，不调用 mock 的生成函数。两份实现出现分歧时测试失败。
- 头文件只包含内联成员函数，测试和 benchmark 可以同时包含。

### 5.2 录制/重放测试

`tests/record_replay_test.cpp`，CTest 名称 `record_replay`。以下四组检查，共五个会话。

1. `direct-copy` 和 `direct-owned`。直接用 `Recorder` 各录 4096 条 256 字节消息。通道带 schema，`PublishTimePolicy::PerMessage` 同时写 log time 和 publish time，两者相差 7 ns；wire sequence 是非连续值。停止后断言 `StopResult.ok()` 和 `FileState::Finalized`，会话目录包含 `data_0000.mcap`、`recording-config.json`、`manifest.json`，并对清单做冒烟检查。
2. 读回。用上游 `mcap::McapReader` 逐条检查 topic、encoding、schema name/encoding/data、log time、publish time、sequence 和 payload。消息数必须等于录制数。
3. 重放。把读回的消息通过第二个 `Recorder` 写进新会话，再读回，逐字段比较两个会话。重放后的消息流必须和第一次完全相同。
4. `runtime-mock`。用 `PluginRuntime` 装配 `MockSourcePlugin` 和 `RecordingFlow`，按宿主方式 `start` 和 `stop`，再读回验证同样的字段和计数。这一场证明插件装配路径可用。

测试只断言用户可观察的产物，即 MCAP 读回内容、会话文件和 `StopResult`。不断言内部计数器、线程顺序或私有函数。重放不新增库 API，测试把读回消息重新送入 `Recorder`。这样验证数据契约和写路径，不引入第二个产品接口。

### 5.3 Benchmark

`benchmarks/core_bench.cpp` 默认套件：

| 场景 | 消息 | 载荷 | 队列预算 | 路径 | 目的 |
|---|---|---|---|---|---|
| record-copy-1k | 20,000 | 1 KiB | 32 MiB | `submit_copy` | 复制路径吞吐与提交延迟 |
| record-owned-1k | 20,000 | 1 KiB | 32 MiB | `submit_owned` | 所有权路径吞吐与提交延迟 |
| record-owned-64k | 1,000 | 64 KiB | 80 MiB | `submit_owned` | 大消息吞吐 |
| runtime-mock-1k | 10,000 | 1 KiB | 16 MiB | 插件装配 | 端到端装配开销 |
| replay-read-1k | 20,000 | 1 KiB | 无 | 上游 reader | 读回吞吐 |
| sync-stop-1k | 2,000 | 1 KiB | 4 MiB | `DurabilityMode::Sync` | fsync 停止耗时 |
| overload | 1,000 | 1 MiB | 1 MiB | 直接 `Recorder` | QueueFull 比例与拒绝延迟 |

吞吐场景的队列预算大于总载荷，避免 QueueFull 把吞吐测试变成过载测试。只有 overload 场景允许拒绝。

固定输出字段：

- submit 吞吐，单位 messages/s 和 MiB/s。owned 行只做队列转移，这两列打印 `-`。
- 提交延迟 p50、p95、p99，单位 µs，逐条计时。
- stop 耗时，单位 ms。
- 端到端吞吐，从第一条提交到 stop 返回，单位 MiB/s。
- 文件字节数和读回消息数。
- overload 场景的接受数、拒绝数和拒绝延迟。

运行口径：

- Release 构建，`-DCMAKE_BUILD_TYPE=Release`，同一编译器、同一输出目录、同一队列预算。
- 建立基线时每个场景至少跑 5 次，报告 median；e2e 的 min/max 写入 README，其余范围见测量机的 final2 CSV。日常单次运行只做功能检查。首次基线不设绝对性能门槛。
- 每次运行结束用上游 reader 核对消息数。不一致时非零退出。overload 场景核对接受数加拒绝数等于提交数。非 overload 场景的 submit 失败、stop 错误或数量不一致都让 benchmark 非零退出。
- 记录机器、CPU、文件系统、编译器、构建类型、队列预算和载荷。跨机器数字不可比。
- `runtime-mock-1k` 包含 mock 的生成和提交循环，`record-copy-1k` 和 `record-owned-1k` 用于隔离 recorder 自身。
- `replay-read-1k` 读取 `record-owned-1k` 生成的会话。
- 提交延迟用 `std::chrono::steady_clock` 逐条计时。计时开销写进 README，结论以吞吐和端到端时间为主，延迟分位数用于发现长尾。
- R5 完成后对 `record-copy-1k` 和 `runtime-mock-1k` 各做一次不报告的剖析，找出限流点并写进 `benchmarks/README.md`。候选限流点包括单写线程、memcpy、MCAP 编码、文件系统和 fsync。没有剖析结果就不写结论。

CLI 和构建：

```sh
./build/bench/robot_mcap_core_bench build/bench/bench-out
```

```cmake
option(ROBOT_MCAP_BUILD_BENCHMARKS "Build benchmark executables" OFF)
if(ROBOT_MCAP_BUILD_BENCHMARKS)
  add_executable(robot_mcap_core_bench benchmarks/core_bench.cpp)
  target_link_libraries(robot_mcap_core_bench
    PRIVATE robot_mcap robot_mcap_upstream Threads::Threads)
  target_include_directories(robot_mcap_core_bench PRIVATE tests)
endif()
```

benchmark 不注册为 CTest。`ROBOT_MCAP_BUILD_BENCHMARKS=OFF` 时构建不受影响。

### 5.4 暂不覆盖

- 精确的 ROS 2 丢包阈值和 DDS 实现矩阵。`benchmarks/ros2_bench.cpp` 和 `ros2_compare.sh` 已覆盖 1 KiB/2 kHz、64 KiB/2 kHz 和实际 10 topic 画像（420 msg/s，约 162.4 MiB/s）；前两档零丢包，实际画像两边开始丢相机帧，自研中位 13 条、rosbag2 中位 18 条。
- ROS 2 录制路径的 CPU 和峰值内存。
- 压缩、分卷、Chunk 大小和 CRC 的对比。这会改变写入配置，属于功能变更。
- 核心路径的 CPU 和峰值内存。跨平台采集成本高，先记录吞吐、延迟和停止耗时。

## 6. PR 计划

依赖关系：

```text
trunk f94a715
  └─ R1 ──> R2 ──> R3 ──> R4 ──> R5 ──> R6
```

六个 PR 依次从上一个 PR 的分支或合并后的 trunk 切出。每个 PR 只做一类变化，构建与测试必须全绿才能进入下一个。R1 到 R3 保持现有三组测试；R4 之后变成四组。工作区现有的 `handoff.md` 删除不属于本计划，不要带进任何 PR。

| PR | 分支 | 依赖 | 触及 |
|---|---|---|---|
| R1 | `refactor/module-common-io-mcap` | trunk | `src/common/`、`src/io/`、`src/mcap/`、`CMakeLists.txt` |
| R2 | `refactor/module-session-recorder` | R1 | `src/session/`、`src/recorder/`、`include/robot_mcap/types.hpp`、`CMakeLists.txt` |
| R3 | `refactor/module-flow-runtime` | R2 | `src/recording_flow/`、`src/plugin_runtime/`、`CMakeLists.txt` |
| R4 | `test/core-record-replay` | R3 | `tests/support/`、`tests/record_replay_test.cpp`、`tests/recorder_lifecycle_test.cpp`、`CMakeLists.txt` |
| R5 | `bench/core-recording` | R4 | `benchmarks/core_bench.cpp`、`benchmarks/README.md`、`CMakeLists.txt` |
| R6 | `docs/module-layout-happy-path` | R5 | `README.md`、`CMakeLists.txt` 注释、`docs/architecture/`、`docs/validation/`、旧设计文档状态行 |

### R1　common / io / mcap

**为什么**　先把技术支撑模块的名字改对，后面两个业务 PR 只处理业务目录。

- [ ] 依赖：从 trunk `f94a715` 切出。基线已确认 3/3 通过。
- [ ] 移动：
  - `src/shared_kernel/sha256.hpp` → `src/common/sha256.hpp`
  - `src/shared_kernel/sha256.cpp` → `src/common/sha256.cpp`
  - `src/shared_kernel/text.hpp` → `src/common/text.hpp`
  - `src/shared_kernel/text.cpp` → `src/common/text.cpp`
  - `src/infrastructure/filesystem/io.cpp` → `src/io/io.cpp`
  - `src/infrastructure/mcap/mcap_file.cpp` → `src/mcap/mcap_file.cpp`
  - `src/infrastructure/mcap/mcap_vendor.cpp` → `src/mcap/mcap_vendor.cpp`
  - `src/infrastructure/mcap/version.hpp` → `src/mcap/writer_version.hpp`
- [ ] 更新 include：
  - `src/common/sha256.cpp`：自身头路径 → `common/sha256.hpp`
  - `src/common/text.cpp`：自身头路径 → `common/text.hpp`
  - `src/io/io.cpp`：`shared_kernel/sha256.hpp` → `common/sha256.hpp`
  - `src/mcap/mcap_file.cpp`：`shared_kernel/text.hpp` → `common/text.hpp`
  - `src/mcap/mcap_vendor.cpp`：`infrastructure/mcap/version.hpp` → `mcap/writer_version.hpp`
  - `src/session_format/domain/documents.cpp`：`shared_kernel/sha256.hpp` → `common/sha256.hpp`
  - `src/recording/domain/message_rules.cpp`：`shared_kernel/text.hpp` → `common/text.hpp`
  - `src/recording/application/recorder.cpp`：`infrastructure/mcap/version.hpp` → `mcap/writer_version.hpp`
- [ ] 把 `src/mcap/writer_version.hpp` 的注释改为中文并指向 `session` 模块。
- [ ] 更新 `CMakeLists.txt` 的源文件路径和分组注释。
- [ ] 结果：`src/` 顶层出现 `common`、`io`、`mcap`；业务目录暂时保持原样。
- [ ] 单元验证：`cmake -S . -B build/core -DBUILD_TESTING=ON && cmake --build build/core && ctest --test-dir build/core --output-on-failure`，3/3 通过。
- [ ] 真实产物验证：`recorder_lifecycle_test` 使用真实会话目录和 `tests/fixtures/session-v1/01-finalized` 对照时间旁路字节；`mcap_roundtrip_test` 用上游 reader 读回真实 MCAP 文件。两者通过即证明移动未改变文件内容。
- [ ] 性能框：纯移动，无可执行语句变化。守卫值为 ctest 总耗时不超过基线的 2 倍（2.56 秒）。超出才需要排查。
- [ ] 残留检查：`grep -rn "shared_kernel\|infrastructure/filesystem\|infrastructure/mcap" src include CMakeLists.txt` 无输出。R1 不处理 `session_format/infrastructure` 和 `plugin_runtime/infrastructure`，它们分别由 R2、R3 移走。

### R2　session / recorder

**为什么**　会话格式和录制核心是两块独立的业务能力，当前被 `session_format` 与 `recording` 两个上下文外加三层目录交叉切开。

- [ ] 依赖：R1 已合并，3/3 通过。
- [ ] 移动：
  - `src/session_format/domain/manifest.hpp` → `src/session/manifest.hpp`
  - `src/session_format/domain/documents.hpp` → `src/session/documents.hpp`
  - `src/session_format/domain/documents.cpp` → `src/session/documents.cpp`
  - `src/session_format/infrastructure/session_artifacts.hpp` → `src/session/session_artifacts.hpp`
  - `src/session_format/infrastructure/session_artifacts.cpp` → `src/session/session_artifacts.cpp`
  - `src/recording/domain/message_rules.hpp` → `src/recorder/message_rules.hpp`
  - `src/recording/domain/message_rules.cpp` → `src/recorder/message_rules.cpp`
  - `src/recording/application/recorder_impl.hpp` → `src/recorder/recorder_impl.hpp`
  - `src/recording/application/recorder.cpp` → `src/recorder/recorder.cpp`
  - `src/recording/application/recorder_writer.cpp` → `src/recorder/recorder_writer.cpp`
- [ ] 更新 include：
  - `src/session/documents.hpp`：`session_format/domain/manifest.hpp` → `session/manifest.hpp`
  - `src/session/documents.cpp`：自身头路径
  - `src/session/session_artifacts.hpp`：`session_format/domain/manifest.hpp` → `session/manifest.hpp`
  - `src/session/session_artifacts.cpp`：自身头路径；`session_format/domain/documents.hpp` → `session/documents.hpp`
  - `src/recorder/recorder_impl.hpp`：`session_format/infrastructure/session_artifacts.hpp` → `session/session_artifacts.hpp`
  - `src/recorder/recorder.cpp`：自身头路径；`recording/domain/message_rules.hpp` → `recorder/message_rules.hpp`
  - `src/recorder/recorder_writer.cpp`：自身头路径；`recording/domain/message_rules.hpp` → `recorder/message_rules.hpp`
  - `src/recorder/message_rules.cpp`：自身头路径
- [ ] 修正 `include/robot_mcap/types.hpp` 里指向 `session_format` 的注释，改成 `session`。
- [ ] 更新 `CMakeLists.txt`。
- [ ] 结果：`src/session/` 完整拥有磁盘契约；`src/recorder/` 完整拥有一次录制；`src/recording/` 只剩流程文件，等待 R3。
- [ ] 单元验证：构建加 ctest，3/3 通过。
- [ ] 真实产物验证：`mcap_roundtrip` 读回真实 MCAP；`recorder_lifecycle` 与 v1 样例逐字段、逐字节对照清单、配置快照和时间旁路。通过即证明会话格式未变。
- [ ] 性能框：纯移动，守卫值同上（不超过 2.56 秒）。
- [ ] 残留检查：`grep -rn "session_format\|recording/domain\|recording/application/recorder" src include CMakeLists.txt` 无输出。流程文件此时仍在 `src/recording/application/`，由 R3 移走。

### R3　recording_flow / plugin_runtime

**为什么**　流程与插件宿主是最后两个还没有业务名目录的能力。完成后 `src/` 顶层就是业务目录清单。

- [ ] 依赖：R2 已合并，3/3 通过。
- [ ] 移动：
  - `src/recording/application/recording_flow.cpp` → `src/recording_flow/recording_flow.cpp`
  - `src/recording/application/prechecks.hpp` → `src/recording_flow/prechecks.hpp`
  - `src/recording/application/prechecks.cpp` → `src/recording_flow/prechecks.cpp`
  - `src/recording/adapters/recording_flow_plugin.cpp` → `src/recording_flow/recording_flow_plugin.cpp`
  - `src/plugin_runtime/domain/dependency_resolution.hpp` → `src/plugin_runtime/dependency_resolution.hpp`
  - `src/plugin_runtime/domain/dependency_resolution.cpp` → `src/plugin_runtime/dependency_resolution.cpp`
  - `src/plugin_runtime/domain/descriptor_rules.hpp` → `src/plugin_runtime/descriptor_rules.hpp`
  - `src/plugin_runtime/domain/descriptor_rules.cpp` → `src/plugin_runtime/descriptor_rules.cpp`
  - `src/plugin_runtime/application/plugin_runtime.cpp` → `src/plugin_runtime/plugin_runtime.cpp`
  - `src/plugin_runtime/application/scope.cpp` → `src/plugin_runtime/scope.cpp`
  - `src/plugin_runtime/application/context.cpp` → `src/plugin_runtime/context.cpp`
  - `src/plugin_runtime/infrastructure/service_registry.hpp` → `src/plugin_runtime/service_registry.hpp`
  - `src/plugin_runtime/infrastructure/service_registry.cpp` → `src/plugin_runtime/service_registry.cpp`
  - `src/plugin_runtime/infrastructure/native_module.hpp` → `src/plugin_runtime/native_module.hpp`
  - `src/plugin_runtime/infrastructure/native_module.cpp` → `src/plugin_runtime/native_module.cpp`
- [ ] 更新 include：
  - `src/recording_flow/recording_flow.cpp`：`recording/application/prechecks.hpp` → `recording_flow/prechecks.hpp`
  - `src/recording_flow/prechecks.cpp`：自身头路径 → `recording_flow/prechecks.hpp`
  - `src/plugin_runtime/*.cpp/.hpp`：所有 `plugin_runtime/{domain,application,infrastructure}/x.hpp` → `plugin_runtime/x.hpp`
- [ ] 更新 `CMakeLists.txt`。
- [ ] 结果：`src/` 顶层为 `common/`、`io/`、`mcap/`、`session/`、`recorder/`、`recording_flow/`、`plugin_runtime/`。`src/recording/` 删除。
- [ ] 单元验证：构建加 ctest，3/3 通过。
- [ ] 真实产物验证：`plugin_runtime_test` 加载真实 `.so` 插件，覆盖 apply/activate 回滚、逆序关闭、原生模块卸载；`recorder_lifecycle` 覆盖无插件直达录制。两者通过即证明插件与流程行为未变。
- [ ] 依赖验证：运行第 3 节的七条 grep，全部无输出。
- [ ] 性能框：纯移动，守卫值同上（不超过 2.56 秒）。
- [ ] 残留检查：`grep -rn "plugin_runtime/domain\|plugin_runtime/application\|plugin_runtime/infrastructure\|recording/adapters\|recording/application" src CMakeLists.txt` 无输出。

### R4　录制/重放 mock 与集成测试

**为什么**　结构稳定后，用宿主实际装配路径录制和重放，证明不依赖 ROS 也能产出可读回、可复现的会话。

- [ ] 依赖：R3 已合并，3/3 通过。
- [ ] 新增 `tests/support/session_reader.hpp`，命名空间 `robot_mcap_test`：`RecordedMessage` 包含 topic、encoding、schema_name、schema_encoding、schema_data、log_time、publish_time、sequence、data；`read_messages(path)` 用上游 reader 返回全部消息，迭代失败时抛出。
- [ ] 修改 `tests/recorder_lifecycle_test.cpp`：删除本地 `RecordedMessage` 和 `read_messages`，改用共享头。现有断言保持不变。
- [ ] 新增 `tests/support/mock_source.hpp`：`MockSourceConfig` 和 `MockSourcePlugin`，只包含公共头和标准库。
- [ ] 新增 `tests/record_replay_test.cpp`：
  - `direct-copy` 和 `direct-owned` 各录 4096 条 256 字节消息，通道带 schema，`PerMessage` 时间策略。
  - 停止后断言 `StopResult.ok()` 和 `FileState::Finalized`，三个会话文件存在，并对清单做冒烟检查。
  - 用 `read_messages` 逐字段验证 MCAP 内容，publish time 与 log time 不同，sequence 非连续。
  - 把读回消息重放进第二个 `Recorder`，再读回，逐字段比较两个会话。
  - `runtime-mock` 用 `PluginRuntime` 装配 `MockSourcePlugin` 和 `RecordingFlow`，录 2048 条 128 字节消息，再读回验证。
  - 测试侧用独立公式生成期望载荷和时间戳，不调用 mock 的生成函数。
- [ ] CMake：新增 `record_replay_test`，链接 `robot_mcap robot_mcap_upstream Threads::Threads`，包含 `tests`，注册测试 `record_replay`，timeout 120。
- [ ] 结果：`ctest` 4/4 通过；`record_replay` 独立运行通过；测试写出真实会话目录。
- [ ] 单元验证：构建加 ctest，4/4 通过。
- [ ] 真实产物验证：`direct-copy`、`direct-owned` 各 4096 条和 `runtime-mock` 2048 条全部读回，字段逐项一致；重放会话与首个会话的消息流一致。任一不一致测试非零退出。
- [ ] 性能框：不是性能测试。`record_replay` 运行时间不超过 5 秒；CTest timeout 120 是硬上限。R4 合并后记录一次 ctest 总耗时，作为 R5 的参考。
- [ ] 边界检查：`tests/support/` 只包含公共头与上游 reader，`grep -rn '#include "' tests/support` 不出现 `src/` 私有路径。

### R5　核心 benchmark

**为什么**　功能验证之后，用可重复的工具记录吞吐、提交延迟和停止耗时基线。后续改动用同一机器、同一构建比较，避免凭感觉判断回归。

- [ ] 依赖：R4 已合并，4/4 通过。
- [ ] 新增 `benchmarks/core_bench.cpp`：实现第 5.3 节的默认场景、固定输出字段、上游 reader 校验和 overload 计数。
- [ ] 新增 `benchmarks/README.md`：构建和运行命令、场景参数、指标口径、环境模板、基线结果、限流点、已知缺口。
- [ ] CMake：新增 `ROBOT_MCAP_BUILD_BENCHMARKS` 选项，默认 OFF；目标 `robot_mcap_core_bench` 链接 `robot_mcap robot_mcap_upstream Threads::Threads`，包含 `tests`；不注册为 CTest。
- [ ] 构建：`cmake -S . -B build/bench -DBUILD_TESTING=ON -DROBOT_MCAP_BUILD_BENCHMARKS=ON -DCMAKE_BUILD_TYPE=Release`，确认缓存里 `CMAKE_BUILD_TYPE=Release`。
- [ ] 运行：`./build/bench/robot_mcap_core_bench build/bench/bench-out`，默认套件退出码为 0。
- [ ] 结果：每个场景打印固定字段；上游 reader 核对消息数；overload 场景核对接受数加拒绝数等于提交数。
- [ ] 基线：每个场景跑 5 次，记录 median；e2e 的 min/max 写入 README，其余范围见测量机的 final2 CSV。把机器、CPU、文件系统、编译器、Release 标志和队列预算写进 README。首次基线不设绝对门槛。
- [ ] 结论模板：README 写一句可发布的结论，例如“在 <机器>、Release、单写线程、64 MiB 队列、<文件系统> 下，1 KiB 消息 submit 吞吐为 X msg/s，p99 提交延迟 Y µs，限流点为 Z”。
- [ ] 限流点：对 `record-copy-1k` 和 `runtime-mock-1k` 各做一次不报告的剖析，把限流点写进 README。候选是单写线程、memcpy、MCAP 编码、文件系统和 fsync。
- [ ] 错误检查：临时把某个场景的读回期望数加 1，确认 benchmark 非零退出，然后恢复。
- [ ] 性能框：本次建立基线，不做比较。后续回归使用同一机器、同一 Release 构建、5 次 median，超过基线 20% 才复查。跨机器数字不比较。
- [ ] 不变量：`ROBOT_MCAP_BUILD_BENCHMARKS=OFF` 时构建不受影响；benchmark 不出现在默认 CTest 列表。

### R6　文档与 happy path

**为什么**　目录和验证工具就位后，读者需要一份能回答“东西在哪、正常路径怎么走、怎么验证、性能怎么测”的文档；README 也要把 happy path 放在失败分支前面。

- [ ] 依赖：R5 已合并，4/4 通过。
- [ ] 新增 `docs/architecture/module-layout.md`：目标目录、模块契约表、依赖图、两条 happy path 调用链、被拒绝的方案。
- [ ] 新增 `docs/validation/v1.md`：测试矩阵（`mcap_roundtrip`、`recorder_lifecycle`、`plugin_runtime`、`record_replay`、`ros2_record_replay`）、覆盖范围、未覆盖范围、复现命令、benchmark 链接。
- [ ] 更新 `README.md`：加 Architecture、Validation、Benchmark 三个链接；示例改用 `if (auto status = ...; !status.ok())` 的短形式；插件装配示例保持原 API 不变。
- [ ] 更新 `CMakeLists.txt` 注释，删掉“DDD 层”措辞，改成“按业务模块分组”。
- [ ] 在 `docs/superpowers/specs/2026-11-21-src-domain-boundaries-design.md` 顶部加一行状态：目录布局已由 `docs/architecture/module-layout.md` 取代，保留为历史设计记录。
- [ ] 验证：`README.md`、`docs/architecture/module-layout.md`、`docs/validation/v1.md`、`benchmarks/README.md` 的相对链接逐个打开；重跑 ctest 确认没有代码回归（文档 PR 理论上零代码改动）。

## 7. 明确不做

- 不改 `include/robot_mcap/` 下的头文件名、路径、类型名或命名空间。
- 不改 `plugins/ros2_jazzy` 的源文件。它只依赖公共头，结构移动对它零影响。
- 不改会话格式、并发模型、错误模型、停止协议。
- 不为单一实现引入接口层，不加 `RecordingHost` 之类的门面。
- 不把 `robot_mcap` 拆成多个 CMake 目标。依赖方向先由 include 规则和检查守住。
- 不重命名类或文件，除非移动后名字与目录完全重复且影响阅读。当前只有 `recording_flow/recording_flow.cpp` 属于这种情况，保留它，因为它与公共头同名，定位最快。
- 本轮不做 ROS 2 benchmark、rosbag2 对比、压缩/分卷/Chunk 参数对比和 CPU/RSS 采集。理由见第 5.4 节。

## 8. 风险与回滚

- 私有 include 漏改会在构建时立刻失败，不会静默改变行为。每个 PR 的构建就是检查。
- 全部移动使用 `git mv`，历史与 blame 保留。单个 PR 可整体 revert 恢复原目录。
- 公共 API 与文件格式未变，外部使用方不需要重新适配，只需重新编译静态库。
- 唯一未在本次验证的是 ROS 2 Jazzy 链路。结构 PR 不触及任何 ROS 插件源文件或公共头，因此按构造不受影响；如需证据，R3 后在 Jazzy 环境单独运行 `ros2_record_replay`。
- `record_replay` 和 benchmark 会写真实会话文件。默认写到 `build/` 下，README 给出清理命令，避免占满磁盘。
- benchmark 在 WSL 上的抖动可能超过 20%。基线必须带机器、文件系统、Release 标志和 5 次 median/range；跨机器数字不比较。抖动大于差异时结论写为“无法区分”。
- mock 数据源是测试代码。它只在 `tests/support/` 出现，不进入库目标，也不改变公共 API。

## 9. 验收总表

| 检查 | 命令 | 通过条件 |
|---|---|---|
| 构建 | `cmake --build build/core` | 无警告错误 |
| 核心测试 | `ctest --test-dir build/core --output-on-failure` | 4/4 通过 |
| 文件格式 | `recorder_lifecycle`（内建样例对照） | 清单、配置、时间旁路逐字节一致 |
| MCAP 往返 | `mcap_roundtrip` | 上游 reader 读回字段一致 |
| 插件生命周期 | `plugin_runtime` | 回滚、顺序、卸载场景全部通过 |
| 录制/重放 | `record_replay` | 五个会话（direct-copy、direct-owned、replay-copy、replay-owned、runtime）全部读回一致，重放会话与首录会话一致 |
| Benchmark 构建 | `cmake ... -DROBOT_MCAP_BUILD_BENCHMARKS=ON -DCMAKE_BUILD_TYPE=Release` | 目标和缓存类型正确 |
| Benchmark 运行 | `robot_mcap_core_bench build/bench/bench-out` | 默认套件退出 0，消息数校验通过 |
| Benchmark 基线 | 每个场景 5 次 | median 和 e2e range 写入 `benchmarks/README.md`；其余范围见 final2 CSV；环境和限流点写入 README |
| 模块依赖 | 第 3 节七条 grep | 无输出 |
| 目录残留 | `find src -maxdepth 2 -type d` | 只出现第 2 节的目录 |
| 文档链接 | 手工打开 README、架构、验证和 benchmark 文档链接 | 无 404 |
