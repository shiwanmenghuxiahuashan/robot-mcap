# 模块布局

状态 2026-11-29。本文描述当前 `src/` 的组织方式、依赖规则和两条主调用链。2026-11-21 的 DDD 分层目录已由本文取代。

## 为什么按业务能力分包

旧布局把每个业务概念拆到 `domain`、`application`、`infrastructure` 三个目录。这个代码库只有约 5,600 行生产代码，每个能力只有一个实现，层目录没有带来第二个实现或可替换边界，只增加阅读时的跳转。

当前规则：

- 目录名描述业务能力，不描述 DDD 层。`domain` 是概念边界，不是目录名。
- 依赖方向保留。它由模块名、include 规则和构建顺序表达。
- 一个公共头对应一个实现目录。读者从接口名就能找到实现。
- 只有一个组合点。`recording_flow` 同时认识 `recorder` 和 `plugin_runtime`。

## 目录

```text
src/
  common/                     # SHA-256、UTF-8 校验，只依赖标准库
    sha256.hpp / sha256.cpp
    text.hpp / text.cpp

  io/                         # 操作系统文件边界
    io.cpp                    # FileSystem、OutputSink、write_file、sha256_hex 包装

  mcap/                       # MCAP 格式适配
    mcap_file.cpp             # 公共 McapFile 的实现
    mcap_vendor.cpp           # 上游 MCAP 头与版本隔离
    writer_version.hpp        # 配置快照记录的上游版本

  session/                    # 一次会话的磁盘契约与发布
    manifest.hpp              # 持久化数据形状
    documents.hpp / .cpp      # 配置快照、清单、时间旁路的纯文本渲染
    session_artifacts.hpp / .cpp  # 目录、临时文件和发布顺序

  recorder/                   # 录制核心：一次录制对应一个 Recorder
    recorder_impl.hpp         # 控制路径和写入路径共享状态
    recorder.cpp              # 公开 API、启动、注册、提交、停止
    recorder_writer.cpp       # 队列、写线程、失败记录、收尾
    message_rules.hpp / .cpp  # 纯校验与时间证据判定

  recording_flow/             # 录制流程：预检、启停编排、插件接入
    recording_flow.cpp        # 预检、启动、停止
    prechecks.hpp / .cpp      # 预检注册表与内置检查
    recording_flow_plugin.cpp # 把 RecordingFlow 接入 PluginRuntime

  plugin_runtime/             # 插件宿主：解析、服务、生命周期、原生模块
    plugin_runtime.cpp        # 运行时编排
    dependency_resolution.hpp / .cpp
    descriptor_rules.hpp / .cpp
    service_registry.hpp / .cpp
    scope.cpp                 # RegistrationHandle 与 Scope
    context.cpp               # 插件装配视图
    native_module.hpp / .cpp
```

公共头保持原来的扁平路径，不随 `src/` 移动。`include/robot_mcap/` 下有 6 个头文件；最后一行是磁盘契约文档，不是头文件。

| 公共头 / 契约 | 实现目录 |
|---|---|
| `include/robot_mcap/types.hpp` | header-only，共享值类型 |
| `include/robot_mcap/io.hpp` | `src/io/` |
| `include/robot_mcap/mcap_file.hpp` | `src/mcap/` |
| `include/robot_mcap/recorder.hpp` | `src/recorder/` |
| `include/robot_mcap/recording_flow.hpp` | `src/recording_flow/` |
| `include/robot_mcap/plugin_runtime.hpp` | `src/plugin_runtime/` |
| `docs/contracts/session-v1.md` | `src/session/` |

## 依赖规则

| 模块 | 负责 | 可以包含 | 禁止包含 |
|---|---|---|---|
| `common` | SHA-256、UTF-8 校验 | 标准库 | 任何项目内头 |
| `io` | 原生 `FileSystem`、`OutputSink` | 公共 `types`/`io`、`common` | 其他模块 |
| `mcap` | 上游 MCAP 写入器适配 | 公共 `types`/`io`/`mcap_file`、`mcap/*`、`common` | `session`、`recorder`、`recording_flow`、`plugin_runtime` |
| `session` | 会话目录、清单、时间旁路、发布顺序 | 公共 `types`/`io`、`session/*`、`common` | `mcap`、`recorder`、`recording_flow`、`plugin_runtime` |
| `recorder` | 状态机、有界队列、写线程、停止协议 | 公共 `recorder`/`types`/`io`、`session/*`、`mcap/*`、`common` | `recording_flow`、`plugin_runtime` |
| `recording_flow` | 预检、录制启停编排、插件形态 | 公共 `recording_flow`/`recorder`/`plugin_runtime`、`recording_flow/*` | 其他模块的私有头 |
| `plugin_runtime` | 服务表、描述符校验、依赖排序、生命周期、原生模块 | 公共 `plugin_runtime`/`types`、`plugin_runtime/*` | `recorder`、`session`、`mcap`、`recording_flow` |
| `plugins/ros2_jazzy` | ROS 2 数据源与回放适配 | 公共头与本插件目录 | `src/` 私有头 |

箭头从依赖方指向被依赖方：

```text
recorder        ──> session, mcap, common
recording_flow  ──> recorder, plugin_runtime
session         ──> common
mcap            ──> common
io              ──> common
plugin_runtime  ──> 公共类型，无私有模块依赖
```

`recording_flow` 是唯一同时依赖 `recorder` 和 `plugin_runtime` 的模块。`plugin_runtime` 不认识录制、会话或 MCAP。

回归检查：

```sh
! grep -rn '#include "recorder/' src/session src/mcap src/io src/common src/recording_flow src/plugin_runtime
! grep -rn '#include "session/' src/mcap src/io src/common src/recording_flow src/plugin_runtime
! grep -rn '#include "recording_flow/' src/recorder src/session src/mcap src/io src/common src/plugin_runtime
! grep -rn '#include "plugin_runtime/' src/recorder src/session src/mcap src/io src/common src/recording_flow
! grep -rn '#include "mcap/' src/session src/io src/common src/recording_flow src/plugin_runtime
! grep -rn '#include "common/' src/recording_flow src/plugin_runtime
! grep -rn '#include "' src/common | grep -v '"common/'
```

## 主调用链

直接录制：

```text
host
└─ Recorder::start()                         [recorder]
   ├─ message_rules: 校验 session_id 和选项    [recorder]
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

公共入口是 `Recorder`、`RecordingFlow` 和 `PluginRuntime`。插件装配需要 `RecordingFlow`、`CoreRecordingSink` 和 `bind_host_service`，但没有额外的 `RecordingHost` 门面。门面只省几行装配，却引入新的所有权和生命周期表面。等宿主重复装配达到第三处再考虑。

## 验证

- 单元和集成测试见 [validation/v1.md](../validation/v1.md)。
- 录制、重放和插件 mock 在 `tests/support/`，集成测试是 `tests/record_replay_test.cpp`。
- 性能基线见 [benchmarks/README.md](../../benchmarks/README.md)。

## 被拒绝的方案

- 按 DDD 层建目录。一个能力横跨三个目录，读者要在层之间跳转。
- 给每个模块拆独立 CMake 目标。当前没有循环依赖，20 个源文件用一个目标更简单。依赖方向由 include 检查和代码评审守住。
- 把公共头移进子目录。6 个扁平头文件已经是稳定 include 契约，移动只增加迁移成本。
- 新增 `RecordingHost` 门面。装配代码只有几行，门面没有删除分支或非法状态。
