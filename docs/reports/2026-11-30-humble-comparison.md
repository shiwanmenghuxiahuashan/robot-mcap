# ROS Humble 本机录制对照：2026-11-30

结论：两个短时负载下，双方都出现过少量漏录。没有证据支持自研超过 Humble rosbag2，也没有测得两者的吞吐上限。

## 环境与方法

Ubuntu 22.04、Linux 6.8、GCC 11.4、16 个逻辑 CPU、ext4。自研 Release，MCAP 固定提交 `9b4d3e36c7f7742541df33e0cff35c95de6af2a1`。对照是 `/opt/ros/humble` 安装的 rosbag2_storage / rosbag2_storage_mcap 0.15.16，不是旁边 rosbag2 源码目录的 HEAD。

两边同发布程序，reliable depth 10，Fast DDS (`rmw_fastrtps_cpp`)，ROS_DOMAIN_ID=173。每档负载 5 秒，各跑 5 轮，逐轮交替运行先后。未隔离其他本机负载。正式复测期间没有并发构建。

## 正式结果

仅统计已通过回放验证的 `build/humble-verified` 二进制。先前 `build/humble/comparison` 是适配过程的探索批次，不合并。

| 负载 | 实现 | 每轮发布 | 每轮漏录（第 1–5 轮） | 漏录中位数（范围） |
|---|---|---:|---|---|
| 64 KiB / 2 kHz，125 MiB/s | ours | 10,000 | 10, 0, 9, 0, 0 | 0 (0–10) |
| 64 KiB / 2 kHz，125 MiB/s | rosbag2 | 10,000 | 0, 0, 0, 48, 0 | 0 (0–48) |
| 十 topic，162.43 MiB/s | ours | 2,100 | 1, 9, 0, 0, 0 | 0 (0–9) |
| 十 topic，162.43 MiB/s | rosbag2 | 2,100 | 8, 1, 2, 0, 1 | 1 (0–8) |

125 MiB/s 两边漏录中位数都为 0；画像下自研中位数 0、rosbag2 为 2。范围重叠，样本少，无法判断稳定优劣。

## 停止耗时

自研约 4–15 ms，rosbag2 约 113–123 ms。计时边界不同：自研是 runtime.stop 加 metadata，rosbag2 是 SIGINT 到进程退出，空闲排空时间也不同。不能据此宣布停止性能或吞吐优势。

## 兼容与验证

Humble 兼容改动包括消息 CMake targets、version 5 metadata、TopicMetadata 字段和官方 rosbag2_transport QoS YAML 序列化，以及 CLI 的位置参数 topic。Humble GenericSubscription 回调无 MessageInfo，自研使用零初始化的中间件时间信息，接收时刻取 now_ns，publish_time 回填并写时间旁路；这是本次路径的额外开销。Jazzy 保留原有回调和元数据路径，当前机器未回归 Jazzy。

Release 构建成功；ctest 5/5 通过，包括 ros2 bag info/play 和独立订阅端载荷核对；bash -n 与 git diff --check 通过。

## 限制

- 本次是完整 ROS 录制链路的固定负载计数，未测 CPU/RSS、持续吞吐、纯存储上限或精确零丢包阈值，未定位瓶颈。
- 双方使用当前默认配置，未统一 CRC、chunk、缓存预算，也没有生产调优。不能据此判断实现本身优劣。
- 漏录按 published-recorded 计算；本批次核对 bag info 总数与 per-topic 数量，没有对所有消息做序列号去重和 payload 校验。独立集成测试校验的是小规模样例。
- 发布端退出前没有显式 wait_for_all_acked，发现、传输与发布端退出均可能影响计数，不能把漏录直接归因于存储层。
- 自研 received 只在提交成功后增加，received=recorded 本身不能排除提交失败，也不能证明漏录都在 DDS。
- 普通 Close 包含页缓存，不是相同持久化保证下的物理磁盘带宽测量。

## 原始证据与复现

原始日志、env.txt（二进制、模块、脚本 SHA）、publisher 计数、bag info 和录制文件在 `build/humble-verified/comparison/`，机器可读汇总为 `summary.json`，不提交。

```sh
source /opt/ros/humble/setup.bash
cmake -S . -B build/humble-verified -DBUILD_TESTING=ON \
  -DROBOT_MCAP_WITH_ROS2=ON -DROBOT_MCAP_BUILD_BENCHMARKS=ON \
  -DCMAKE_BUILD_TYPE=Release \
  -DFETCHCONTENT_SOURCE_DIR_FOXGLOVE_MCAP=/tmp/robot-mcap-pinned-perf
cmake --build build/humble-verified -j 4
export ROS_LOG_DIR=/tmp/robot-mcap-humble-logs
export ROS_DOMAIN_ID=173
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
ctest --test-dir build/humble-verified --output-on-failure
bash benchmarks/ros2_repeat.sh build/humble-verified build/humble-verified/new-comparison 5
```

MCAP 目录需导出上述固定提交的 cpp/mcap。本次正式批次由 `/tmp/run-humble-performance-final.sh` 执行；仓库中的重复脚本保持相同轮数、负载、时长、顺序，并要求新输出目录。
