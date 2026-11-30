# 2026-11-30 本机核心性能基线

结论：完成自研核心 5 轮测量，未完成 rosbag2 对照，不能据此判断两者优劣。

## 环境与方法

Ubuntu 22.04、GCC 11.4、16 个逻辑 CPU、Release、ext4。开始时 load average 为 5.70 / 4.45 / 4.20；没有隔离其他负载。MCAP 使用项目固定提交 `9b4d3e36c7f7742541df33e0cff35c95de6af2a1`，从本地仓库导出构建，没有使用本地 MCAP HEAD。

每轮运行现有完整核心套件，共 5 轮。端到端指标采用 benchmark 定义的提交加停止时间；读回校验位于其计时之外。35 个场景结果均 verified=true，ctest 4/4 通过。

| 场景 | 端到端 MiB/s 中位数（最小–最大） |
|---|---|
| record-copy-1k | 1033.16 (972.93–1043.94) |
| record-owned-1k | 1784.37 (1633.35–1852.60) |
| record-owned-64k | 3039.69 (2964.42–3229.00) |
| runtime-mock-1k | 1592.93 (1488.26–1618.50) |
| replay-read-1k | 2747.91 (2628.36–2780.62) |
| sync-stop-1k | 415.14 (158.42–452.95) |

overload 每轮接受 2 条、拒绝 998 条，属于预期过载验证，不报告吞吐。

## 限制

- 普通 Close 场景不保证持久化，包含操作系统页缓存；每个场景仅数至数十毫秒、总载荷约 2–63 MiB，不是持续写盘压力测试。不能把约 3 GiB/s 当作物理磁盘带宽。
- Sync 场景每轮仅约 2 MiB，波动大，不能外推到大规模持续同步写入。
- `/usr/bin/time -v` 记录整个套件（包括读回和各场景）的资源消耗，不是单场景或纯写入 CPU/RSS；原始记录见下方目录。
- 单独的 strace 剖析不进入性能统计。其系统调用累计时间中 futex 约 67%、write 约 21%、read 约 10%；包含线程等待及计时外读回，无法据此确认唯一瓶颈，更不能解释成 CPU 时间比例。
- 本机只有 ROS Humble。启用 ROS 适配构建时缺少 Jazzy 风格的 std_msgs::std_msgs、sensor_msgs::sensor_msgs、nav_msgs::nav_msgs 等导出 target，配置失败。因此本次没有运行 ROS 对照，也没有测得两边最大零丢包负载。
- 上次基线来自另一台机器及 WSL 9p 文件系统，不能用本次数字计算性能提升。

## 复现与原始结果

```sh
cmake -S . -B build/perf -DBUILD_TESTING=ON \
  -DROBOT_MCAP_BUILD_BENCHMARKS=ON -DROBOT_MCAP_WITH_ROS2=OFF \
  -DCMAKE_BUILD_TYPE=Release \
  -DFETCHCONTENT_SOURCE_DIR_FOXGLOVE_MCAP=/tmp/robot-mcap-pinned-perf
cmake --build build/perf -j 4
ctest --test-dir build/perf --output-on-failure
/usr/bin/time -v build/perf/robot_mcap_core_bench build/perf/results/new-run
```

其中 `/tmp/robot-mcap-pinned-perf` 是上述固定提交的 `cpp/mcap` 导出目录。

原始结果保存在本机 `build/perf/results/`：`run-{1..5}.csv`、`run-{1..5}.resources`、`ctest.txt`、`profile-strace.txt`。该目录不提交。

## 完成对照还需什么

在同一 Jazzy 环境下构建双方，统一 CRC、chunk、压缩、缓存预算和持久化口径；交替运行两边各至少 5 次。分别测不经 DDS 的存储路径和完整 ROS 录制路径，增加持续负载扫描、CPU/RSS、消息完整性验证及独立 profiling，再判断优势和瓶颈。

后续已完成 Humble 适配与对照，见 [Humble 报告](2026-11-30-humble-comparison.md)。本文的环境阻碍描述仅针对核心测量当时。
