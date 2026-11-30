# 直接存储层对照与 ROS 持续负载筛查：2026-11-30

## 结论

在 CRC、chunk、压缩和索引一致的直接文件写入中，当前项目依赖组合比已安装 Humble MCAP 插件快约 46%–66%。但这不能归因于自研录制架构：项目固定的 MCAP 2.2.0 使用硬件加速 CRC，Humble MCAP 0.8.0 使用软件查表 CRC。CRC 关闭实验及相同 CRC workload 的跨版本实验支持这个解释。

这意味着已有可复现的配置/依赖组合优势，尚未证明自研队列、会话管理或 ROS 链路有同等优势。

## 直接文件写入

环境：Ubuntu 22.04、GCC 11.4、Release、16 个逻辑 CPU、ext4；CPU 型号报告 Intel Core i9-14900K。开始时 load average 3.34 / 3.54 / 3.58，未隔离机器负载。双方不经过 DDS、Recorder 队列或 rosbag2_cpp Writer，比较 McapFile 与 Humble 0.15.16 的 MCAP Storage 插件。

每次写入 4096 MiB，1 KiB / 64 KiB 消息，双方交替各 5 次。使用同一 16 MiB 预生成伪随机 payload 池，计时区间不生成或分配 payload。时间包括打开、通道注册、全部写入和关闭；fsync 行在关闭后额外对数据文件 fsync。逐条读回校验放在计时与 CPU 计量之外。

统一：1 MiB chunk、无压缩、chunk CRC 和 summary CRC 开启、消息索引/chunk 索引/summary 开启。实际读回验证所有 chunk CRC、索引、压缩字段和 chunk 大小，逐条验证时间戳/顺序、完整 payload、topic、schema 名称和计数。双方均通过。

| 消息 | 模式 | 自研 MiB/s 中位数（范围） | Humble MiB/s 中位数（范围） | 中位数比值 |
|---|---|---|---|---|
| 1 KiB | close | 2469 (2356–2518) | 1486 (1477–1508) | 1.66x |
| 1 KiB | fsync | 2060 (1688–2155) | 1409 (1384–1476) | 1.46x |
| 64 KiB | close | 2943 (2352–3243) | 1788 (1756–1829) | 1.65x |
| 64 KiB | fsync | 2496 (2451–2595) | 1601 (1562–1632) | 1.56x |

CPU 是 getrusage 的用户加内核 CPU 秒，仅计写入及收尾。峰值 RSS 在读回前采样，包含预生成池与已加载库，不是队列内存。

| 消息 | 模式 | 自研 CPU 秒 | Humble CPU 秒 | 自研峰值 RSS KiB | Humble峰值 RSS KiB |
|---|---|---:|---:|---:|---:|
| 1 KiB | close | 1.65 | 2.73 | 27604 | 28048 |
| 1 KiB | fsync | 1.82 | 2.76 | 27500 | 28204 |
| 64 KiB | close | 1.38 | 2.28 | 23352 | 24032 |
| 64 KiB | fsync | 1.45 | 2.36 | 23168 | 24016 |

## CRC 原因诊断

以下不是同等保证的性能竞赛，而是单因素消融：仅关闭 Humble 插件的 chunk CRC，其他选项保持不变，各跑 5 次。每个输出也检查 CRC 字段确实为 0，避免配置被忽略。

| 消息 | 模式 | Humble 关闭 CRC MiB/s 中位数（范围） |
|---|---|---|
| 1 KiB | close | 2329 (1956–2365) |
| 1 KiB | fsync | 1980 (1803–2072) |
| 64 KiB | close | 3341 (3021–3478) |
| 64 KiB | fsync | 2705 (2401–2816) |

相同 CRC probe 分别使用两版实际头文件编译（GCC -O3），同一 1 MiB buffer 计算 4096 次，共 4 GiB。五轮交替，最终 checksum 完全相同：
- current：中位 37760 MiB/s，范围 36528–38341。
- humble：中位 3212 MiB/s，范围 3184–3230。

这个 micro workload 主要来自缓存，不是磁盘带宽。它证明两版 CRC 成本确实有巨大差异；不能把 probe 倍数当作端到端倍数。关闭 CRC 后 Humble 吞吐接近或超过当前自研组合，说明不应把正常对照的差距宣传成自研架构优势。若要区分版本与封装开销，需要让双方使用相同 MCAP 实现重测。

## 测量边界

- Close 是页缓存写入，不能作为持续磁盘带宽。fsync 仅同步数据文件，不代表会话目录或 manifest 的崩溃一致性，两边没有比较完整会话契约。
- 4 GiB 文件在本机只需约 1–3 秒。这是较大的直接写入测试，仍不是 10 分钟持久负载。
- payload 为确定性 raw bytes，借用 CDR encoding 比较字节存储；它不是合法 std_msgs/Byte CDR，不能用作 ROS 回放文件。双方 schema 内容和 profile 不完全相同，文件元数据略有差异。
- rosbag2 storage 使用预生成消息 shared_ptr，McapFile 借用同一份 payload；未包含 DDS 接收或 Recorder 所有权交接成本。
- perf 在沙箱内外均因 perf_event_paranoid=4 被内核拒绝，未修改系统配置。CRC 原因来自源码、独立微测和关闭 CRC 的对照，不是采样火焰图；尚未排除其他贡献。

## 原始证据与复现

`build/storage-comparison/formal/` 为正式五轮，`no-crc-checked/` 为 CRC 关闭五轮，`crc-probe/` 为跨版本 CRC 实验。每次正确性验证后删除该次生成的数据文件，CSV 和诊断保留。`no-crc-ablation/` 是最初配置被忽略的失败诊断，不进入统计。

```sh
python3 benchmarks/storage_repeat.py \
  build/humble-verified/plugins/ros2_jazzy/robot_mcap_storage_compare \
  build/storage-comparison/new-formal --mib 4096 --rounds 5
python3 benchmarks/storage_repeat.py \
  build/humble-verified/plugins/ros2_jazzy/robot_mcap_storage_compare \
  build/storage-comparison/new-ablation --mib 4096 --rounds 5 --ablation
c++ -O3 -std=c++17 -I /tmp/robot-mcap-pinned-perf/cpp/mcap/include \
  benchmarks/storage_crc_probe.cpp -o /tmp/crc-current
c++ -O3 -std=c++17 -I /opt/ros/humble/include/mcap_vendor \
  benchmarks/storage_crc_probe.cpp -o /tmp/crc-humble
```

构建仍使用 Humble Release，并启用 ROBOT_MCAP_WITH_ROS2 和 ROBOT_MCAP_BUILD_BENCHMARKS。

## 完整 ROS 链路：60 秒筛查

每档一组双方配对，不是五轮确认。64 KiB payload，可靠传输，发布器等待订阅就绪后开始，
退出前等待所有 ACK。每条消息携带唯一序号，读回反序列化并检查序号重复、缺失及所有 payload 字节。
统一 1 MiB chunk、CRC、索引、无压缩；rosbag2 cache 每缓冲 32 MiB（双缓冲约 64 MiB），
自研 queued-payload 预算 64 MiB。这是近似队列预算对齐，不是总内存严格相等。
Humble 自研路径还写时间回填旁路；没有移除这项产品功能来争取数字。

| 请求 payload MiB/s | 时长 | 每侧发布 | 自研缺失 | rosbag2 缺失 |
|---|---|---:|---:|---:|
| 125 | 60 秒 | 120,000 | 6 | 23 |
| 250 | 60 秒 | 240,000 | 70 | 81 |
| 500 | 60 秒 | 480,000 | 528 | 803 |

双方发布器均达到请求速率；所有录制消息序号无重复、payload 无损坏，序号缺失数与发布减录制数一致。
本批自研缺失数较少，但每档只有一组、未隔离机器、未定位缺失来源，不能据此声明稳定优势。
三个档位双方都没有零缺失，因此本次没有得到最大零丢失速率，也没有确认 DDS 或磁盘哪个先限制了链路。
直接文件层约 1.5 倍差异没有在这批完整 ROS 测试中形成同等幅度的录制数量差异。
没有采样该批完整 ROS 的 CPU/RSS，不把直接文件层的资源数字移用于 ROS。

原始产物位于 `build/storage-comparison/ros-screening/`，包括 env.txt、发布/录制日志、
两侧 `.verify`、bag info、MCAP 与清单，总量约 103 GiB。可以继续用于缺失序号定位。
脚本 `benchmarks/ros2_scan.sh` 保留本批配置和 60 秒默认时长。

```sh
ROS_LOG_DIR=/tmp/robot-mcap-humble-logs ROS_DOMAIN_ID=175 \
RMW_IMPLEMENTATION=rmw_fastrtps_cpp \
bash benchmarks/ros2_scan.sh build/humble-verified build/storage-comparison/new-scan 60
```

## 当前决策

可以陈述：相同 CRC 与索引要求下，当前项目采用的新版 MCAP 在本机直接写入比 Humble 安装组合更快、CPU 更低。
不能陈述：自研 Recorder 架构比 rosbag2 更先进，或可稳定零丢失承载更高 ROS 负载。
下一次有区分力的实验应把 rosbag2 后端升级到相同 MCAP 实现后重测，并对实际业务负载各跑至少五轮。
若升级后差距消失，应把收益归于依赖升级，优先复用这一优化，而不是据此维护第二套录制栈。

后续已完成 [相同 MCAP 版本对照](2026-11-30-same-mcap-comparison.md)：64 KiB 差距基本消失，支持主要收益来自依赖升级。
