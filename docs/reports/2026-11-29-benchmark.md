# robot-mcap benchmark 报告

日期 2026-11-29。本文汇总核心录制 benchmark、ROS 2 单 topic 对照和实际机器人 10-topic 画像的结果。详细方法、命令和原始日志说明见 [benchmarks/README.md](../../benchmarks/README.md)。

## 环境

- 核心 benchmark 在 WSL Ubuntu、GCC 11.4，Release，输出在 9p 挂载上。
- ROS 2 benchmark 在 WSL Ubuntu 24.04 Jazzy、GCC 13.3，Release，Fast DDS（构建默认，环境未覆盖 `RMW_IMPLEMENTATION`），20 vCPU。
- ROS 2 数字来自同一个 Release 二进制，`bench_sha256=281b72c1ea1b...`；每组 run 的 `env.txt` 记录 bench 和 module SHA。
- 所有数字是 5 次运行的中位数，括号内是 min-max。跨机器和跨文件系统不可比。

## 核心 benchmark

场景、队列预算和方法见 [benchmarks/README.md](../../benchmarks/README.md)。摘录关键结果：

| 场景 | 端到端 MiB/s 中位数 (min-max) | p99 提交延迟 µs | 停止 ms | 备注 |
|---|---|---|---|---|
| record-copy-1k | 235.70 (195.79-236.52) | 2.85 | 71.47 | 复制路径 |
| record-owned-1k | 256.36 (250.64-269.31) | 0.79 | 73.92 | owned 的 submit 吞吐是队列交接，不报 |
| record-owned-64k | 310.33 (260.01-329.64) | 0.63 | 201.27 | 大消息 |
| runtime-mock-1k | 193.10 (160.30-197.64) | - | 40.02 | PluginRuntime 装配 |
| replay-read-1k | 324.95 (220.99-345.23) | - | 0 | 上游 reader 读回 |
| sync-stop-1k | 98.84 (77.74-101.40) | 3.52 | 19.34 | DurabilityMode::Sync |
| overload | 不适用 | 0.13 | 11.42 | 2 接受、998 拒绝 |

`record-copy-1k` 的 p99 在 5 次里有一次 14.34 µs，其余在 2.51 到 2.99 µs。单次数字不可用于回归判断，回归看同一环境的 5 次中位数和范围。

## ROS 2 单 topic 对照

同一个发布程序、topic、payload 和速率，自研 `ros2_source` 与 `rosbag2` 的 mcap 录制各跑 5 次。QoS 都是 reliable、depth 10。

| 负载 | 实现 | 发布 | 录制 | 丢弃 | MCAP bytes | session bytes | 收尾 ms 中位数 (min-max) |
|---|---|---|---|---|---|---|---|
| 1 KiB / 2 kHz | 自研 | 10,000 | 10,000 | 0 | 10,876,427 | 10,879,099 | 25.8 (19.0-27.8) |
| 1 KiB / 2 kHz | rosbag2 | 10,000 | 10,000 | 0 | 10,879,714 | 10,881,012 | 36.5 (33.2-37.9) |
| 64 KiB / 2 kHz，125 MiB/s | 自研 | 10,000 | 10,000 | 0 | 656,086,685 | 656,089,358 | 26.9 (22.9-29.3) |
| 64 KiB / 2 kHz，125 MiB/s | rosbag2 | 10,000 | 10,000 | 0 | 656,120,254 | 656,121,552 | 35.2 (30.7-36.7) |

- 两档负载两边都录满 10,000 条，零丢弃。
- 文件大小差异在 0.04% 以内，来自 MCAP 头、索引和元数据。
- 停止口径不同。自研是 `runtime.stop()` 加 metadata 写入，rosbag2 是 `SIGINT` 到进程退出。表格只记录各自收尾时间，不能比倍数。

## ROS 2 实际机器人画像

10 个 topic，420 msg/s，约 162.4 MiB/s 配置 payload。默认 reliable 传输，作为录制器对照。

| topic | 类型 | 速率 | 单条 payload |
|---|---|---|---|
| 5 路相机 `/camera/{front_left,front_right,left,right,rear}` | `sensor_msgs/msg/Image`，640x480 rgb8 | 每路 30 Hz | 921,600 |
| 左右臂 `/arm/{left,right}/joint_states` | `sensor_msgs/msg/JointState`，7 关节 | 每路 100 Hz | 约 232 |
| 底盘 `/chassis/odom` | `nav_msgs/msg/Odometry` | 50 Hz | 约 768 |
| 前后雷达 `/lidar/{front,rear}` | `sensor_msgs/msg/PointCloud2`，10 万点 | 每路 10 Hz | 1,600,000 |

5 次中位数：

| 实现 | 发布 | 录制 (min-max) | 丢弃 (min-max) | MCAP bytes | session bytes | 收尾 ms (min-max) |
|---|---|---|---|---|---|---|
| 自研 | 2,100 | 2,087 (2,072-2,090) | 13 (10-28) | 839,315,488 | 839,327,190 | 30.2 (25.1-35.6) |
| rosbag2 | 2,100 | 2,082 (2,053-2,085) | 18 (15-47) | 835,426,692 | 835,434,735 | 38.1 (37.0-39.7) |

- 丢的几乎都是相机帧。5 次里 run-2 自研前雷达丢 1 条，run-5 rosbag2 前雷达丢 1 条；关节和底盘完整。
- 中位数上自研略多、丢得略少，但两级区间重叠，不构成稳定优势。
- 这个画像超过本机零丢包能力。`ALLOW_DROP=1` 记录丢包；默认情况下有丢包会非零退出。
- 停止口径与单 topic 相同，不能比倍数。
- 自研队列 64 MiB；rosbag2 Jazzy 默认 cache 100 MiB，双缓冲约 200 MiB。自研日志的 received 等于 recorded，说明丢包发生在 DDS 侧；rosbag2 没有 received 计数。

### best-effort 传感器警告

真实相机和雷达常用 best-effort。这个画像用 best-effort 试跑时，WSL 的 9p 输出上几乎录不到大消息：自研只录到 3 帧相机、0 帧雷达，rosbag2 相机和雷达都是 0，关节和底盘正常。实际机器人如果使用 best-effort 传感器，需要先降低分辨率、点数或速率，或者确认驱动使用 reliable。切换方式是把 `camera_topic`/`lidar_topic` 里的 `reliable` 改成 false。

## 结论

- 在零丢包的受控负载下，自研和 rosbag2 都能录满，文件大小差异可以忽略；停止收尾时间因口径不同不做倍数结论。
- 在 162.4 MiB/s 的实际画像下，两边都开始丢少量相机帧。自研中位 2,087 条、丢 13 条；rosbag2 中位 2,082 条、丢 18 条。区间重叠，不能据此判断稳定优劣。
- 这个画像在 WSL 的 9p 输出上已经超过零丢包能力；best-effort 传感器在此画像下几乎不可录。实际机器人需要按真实分辨率、点数、速率和 QoS 调低负载或确认传输方式。
- 没有测 CPU 和峰值内存，也没有找精确的 ROS 2 丢包阈值。

## 复现

```sh
# 核心 benchmark
cmake -S . -B build/bench -DBUILD_TESTING=ON \
  -DROBOT_MCAP_BUILD_BENCHMARKS=ON -DCMAKE_BUILD_TYPE=Release
cmake --build build/bench
./build/bench/robot_mcap_core_bench build/bench/bench-out

# ROS 2 单 topic
source /opt/ros/jazzy/setup.bash
bash benchmarks/ros2_compare.sh \
  build/jazzy/plugins/ros2_jazzy/robot_mcap_ros2_bench \
  build/jazzy/plugins/ros2_jazzy/librobot_mcap_ros2_source.so \
  build/jazzy/ros2-bench 1024 2000 5

# ROS 2 实际画像
PROFILE=realistic ALLOW_DROP=1 bash benchmarks/ros2_compare.sh \
  build/jazzy/plugins/ros2_jazzy/robot_mcap_ros2_bench \
  build/jazzy/plugins/ros2_jazzy/librobot_mcap_ros2_source.so \
  build/jazzy/ros2-bench-real 1 1 5
```

## 验证

- 核心 ctest 4/4。
- Jazzy ctest 5/5，包含 `ros2_record_replay`。
- ROS 2 单 topic 和实际画像各 5 次，结果见上表。
