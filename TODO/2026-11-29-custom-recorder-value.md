# 自研录制器与 rosbag2 的取舍

日期 2026-11-29。本文回答一个问题：性能打平后，自研录制器还有没有存在价值。依据是 [benchmark 报告](../docs/reports/2026-11-29-benchmark.md)、[ROS 2 写入器调研](../docs/research/2026-11-11-ros2-writer-comparison.md)、[会话契约](../docs/contracts/session-v1.md) 和当前代码走读。

## 结论

性能上没有优势。三组对照都支持打平，不支持自研更快。

自研的真实价值只剩两条：ROS 无关的核心，以及带 manifest、时间旁路和失败语义的会话契约。这两条只有产品真的需要时才算优势。如果目标只是录 ROS 2 bag，rosbag2 更合适。

## 实测数据

| 负载 | 自研 | rosbag2 | 结论 |
|---|---|---|---|
| 1 KiB / 2 kHz | 10,000 条，0 丢，10.88 MB | 10,000 条，0 丢，10.88 MB | 打平 |
| 64 KiB / 2 kHz | 10,000 条，0 丢，656.09 MB | 10,000 条，0 丢，656.12 MB | 打平，文件差 0.04% |
| 实际画像 162.4 MiB/s | 2,087 条，丢 13（10-28） | 2,082 条，丢 18（15-47） | 区间重叠，不构成优势 |

停止时间自研低 8 到 10 ms，但口径不同。自研算 `runtime.stop()` 加 metadata 写入，rosbag2 算 SIGINT 到进程退出。这个差值不能当优势。CPU 和峰值内存没有测，不能声称更省资源。`submit_owned` 少一次拷贝，但这两档负载没有测出吞吐差异。

实际画像两边都丢相机帧，说明 162.4 MiB/s 已经超过这台机器的零丢包能力。best-effort 试跑更差，自研 3 帧相机、0 帧雷达，rosbag2 相机和雷达都是 0。真实传感器的 QoS 还没有跑通。

## 已经兑现的优势

1. ROS 无关的核心。核心不包含 ROS，ROS 2 只是可选插件。同一套录制器可以接非 ROS 数据源。
2. 会话产物。`manifest.json` 记录文件状态、通道快照、统计、诊断和持久化确认。`timing.ndjson` 保存逐消息时间证据。`recording-config.json` 记录构建和启动参数。rosbag2 的标准产物是 bag 加 `metadata.yaml`，没有这套审计面。
3. 失败语义。`StopResult` 分开文件状态、持久化状态和停止原因。失败会话保留 `.partial` 并尽力发布失败清单。写入、同步和清单失败都有故障注入测试。
4. 可测试性。mock 源、录制重放和插件生命周期都有确定性测试。这是维护优势，不是运行优势。

## 还没有兑现的部分

- ROS 2 的 MCAP profile、Channel QoS、类型哈希和嵌入式 rosbag2 元数据都没有。旧 review 的 F-01 到 F-13 适配问题仍然成立。
- `recording-config.json` 不写 ROS 2 profile 和 adapter 的实际 topic/QoS。
- Windows 的 `DurabilityMode::Sync` 恒定失败。`src/io/io.cpp` 用 `FILE_READ_ATTRIBUTES` 打开目录后调用 `FlushFileBuffers`，本机实测返回 5，改用 `GENERIC_WRITE` 后成功。
- `ros2_source` 的非 QueueFull 提交失败会静默丢消息。
- 压缩、分卷、CLI 和 rosbag2 存储插件都没有。
- 契约里的检查任务和报告只是文档，这个仓库没有实现。
- best-effort 传感器在 162.4 MiB/s 画像下几乎录不到大消息，真实机器人需要先降低分辨率、点数或速率，或者确认驱动使用 reliable。

## 代价

你在维护第二套 ROS 录制栈。rosbag2 有生态、工具、压缩、分卷和长期维护。每次 ROS 发行版、DDS 实现或消息定义格式变化，适配层都要跟。旧 review 的适配问题就是这笔成本的账单。

## 建议

只录 ROS 2，下游用 `ros2 bag`、Foxglove 或 rosbag2 工具，直接用 rosbag2。性能打平，生态成熟，维护成本低。把 manifest、QC 和时间证据做成 bag 的后处理，仍能保留数据治理的价值。

需要非 ROS 数据源、会话审计、逐消息时间证据或确定性失败语义，保留核心，但把定位改成“带会话契约的录制 SDK”，ROS 2 只是其中一个数据源。先补 P0 的 ROS 2 元数据、schema 兼容和 config snapshot，否则“契约优势”只是文档里的。

两个前提都不是硬需求，应该停。性能打平不足以支撑第二套实现。

## 决策问题

1. 是否有非 ROS 数据源需要同一套录制器？
2. 下游是否要求 manifest、逐消息时间证据或 QC 报告？
3. 团队是否愿意承担第二套录制栈的维护？

任何一条是硬需求，保留核心并收窄定位。三条都不是，迁移到 rosbag2，把契约能力做成后处理。

## rosbag2 storage plugin 作为后端

结论是可行，但架构上不建议。技术上没有硬阻塞，代价是核心从“无 ROS 依赖”变成“有一个 ROS 后端”，还要新增一层存储抽象。

### 要做的改造

1. 它不是我们 `PluginRuntime` 的 `IPlugin`。它实现的是 `rosbag2_storage::ReadWriteInterface`，生命周期是 `open`、`create_topic`、`write`、`close`，不是 `describe`、`apply`、`activate`。要用我们的 runtime 托管，还要再写一个包装插件。
2. 在核心抽一个 `StorageBackend` 接口。现在 `Recorder` 直接持有 `McapFile`，没有虚接口，写入路径是固定的。
3. 写一个 `Rosbag2StorageBackend`，包装 `StorageInterface` 和 pluginlib。要映射 `ChannelSpec` 到 `TopicMetadata` 加 `MessageDefinition`，`MessageView` 或 `OwnedMessage` 到 `SerializedBagMessage`。
4. 处理生命周期差异。我们的 `SessionArtifacts` 管 `.partial`、rename 和 manifest；rosbag2 的 storage plugin 期望一个 bag URI，文件命名和 `metadata.yaml` 由 rosbag2 的 writer 层管理。两边对“谁拥有文件”的假设不同。
5. 把 ROS 依赖限制在可选后端里。非 ROS 构建仍然用 `McapFile`，于是维护两套后端、两套行为和两套测试矩阵。

### 会丢什么

- `SerializedBagMessage` 只有 `recv_timestamp`、`send_timestamp`、`topic_name` 和 `serialized_data`。没有 sequence，也没有 `SourceClock`。契约要求“有原生序号就保存”，这条会退化成 0。
- `SessionArtifacts` 的发布顺序和 durability 语义不再完全由我们控制。
- 核心的 ROS 无关性和单后端简单性没了。

### 能得到什么

- rosbag2 的 MCAP profile、Channel QoS、类型哈希、嵌入式元数据和压缩、分卷。
- 但前四项不需要引入整个 storage plugin。给 `McapFile` 补两个字段就够：
  - `FileOptions.profile`
  - `ChannelSpec.metadata`，用来放 `offered_qos_profiles` 和 `topic_type_hash`
  ROS 适配层填这些值。这是调研文档 P0 的最小改动。

### 判断

- 要 ROS 2 元数据完整，改 `McapFile`，不要接 rosbag2 的 storage plugin。
- 要让 `ros2 bag record` 用我们的写入器，反过来做 storage plugin，那是另一个方向。
- 要复用 rosbag2 的存储代码作为核心后端，收益不抵代价。

最小改动是补 profile 和 channel metadata 两个字段，不是引入一层后端抽象。rosbag2 的存储插件是 ROS 边界，应该待在适配层，不该进核心。

## 依据

- [benchmark 报告](../docs/reports/2026-11-29-benchmark.md)
- [ROS 2 写入器调研](../docs/research/2026-11-11-ros2-writer-comparison.md)
- [会话落盘契约 v1](../docs/contracts/session-v1.md)
- [v1 code review](../docs/reviews/2026-11-13-v1-code-review.md)
