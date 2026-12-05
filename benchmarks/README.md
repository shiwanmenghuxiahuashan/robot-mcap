# robot-mcap 核心 benchmark

在固定机器和 Release 构建下记录录制、插件装配和读回的吞吐与提交延迟基线。用于发现回归，不做跨机器比较。

## 构建

```sh
cmake -S . -B build/bench -DBUILD_TESTING=ON \
  -DROBOT_MCAP_BUILD_BENCHMARKS=ON -DCMAKE_BUILD_TYPE=Release
cmake --build build/bench
```

确认 `build/bench/CMakeCache.txt` 里 `CMAKE_BUILD_TYPE:STRING=Release`，或多配置生成器下查看输出头部的 `# build_type`。没有 Release 的数字不进入基线。

## 运行

```sh
./build/bench/robot_mcap_core_bench build/bench/bench-out
./build/bench/robot_mcap_core_bench build/bench/bench-out record-owned-1k
```

输出是一行表头加每个场景一行 CSV。`#` 开头的是环境信息。

清理输出：

```sh
rm -rf build/bench/bench-out
```

## 场景

| 名字 | 消息 | 载荷 | 队列预算 | 路径 |
|---|---|---|---|---|
| record-copy-1k | 20,000 | 1 KiB | 32 MiB | `submit_copy` |
| record-owned-1k | 20,000 | 1 KiB | 32 MiB | `submit_owned` |
| record-owned-64k | 1,000 | 64 KiB | 80 MiB | `submit_owned` |
| runtime-mock-1k | 10,000 | 1 KiB | 16 MiB | 插件装配 |
| replay-read-1k | 20,000 | 1 KiB | 无 | 上游 reader |
| sync-stop-1k | 2,000 | 1 KiB | 4 MiB | `DurabilityMode::Sync` |
| overload | 1,000 | 1 MiB | 1 MiB | 直接 `Recorder` |

吞吐场景的队列预算大于总载荷，避免 QueueFull 把吞吐测试变成过载测试。只有 overload 允许拒绝。

## 指标

- `submit_ms`、`msgs_per_s`、`submit_mib_per_s` 描述提交阶段。`submit_owned` 只做队列转移，所以 owned 行的吞吐列打印 `-`；这些行的 `p50/p95/p99` 仍然测的是队列交接延迟。replay 行的 `submit_*` 列是读取阶段，`stop_ms` 为 0。
- `p50_us`、`p95_us`、`p99_us` 是逐条提交延迟。`std::chrono::steady_clock` 计时，包含计时器自身开销。owned 的 p50 接近两次时钟调用的下限，不用于回归判断。runtime 和 replay 场景没有逐条延迟，填 `-`。
- `stop_ms` 是 `stop()` 或 `runtime.stop()` 的耗时。
- `e2e_mib_per_s` 是提交加停止的总吞吐。
- `file_bytes` 是 `data_0000.mcap` 的字节数。
- `accepted`、`rejected` 是提交结果计数。
- `read_back` 和 `verified` 来自上游 reader 的读回校验。`verified=false` 时进程非零退出。

## 口径

- Release 构建，同一编译器、同一机器、同一输出目录、同一队列预算。
- 建立基线时每个场景跑 5 次，记录 median 和 min/max。日常单次运行只做功能检查。
- 跨机器和跨文件系统不可比。
- `runtime-mock-1k` 包含 mock 的生成和提交循环。`record-copy-1k` 和 `record-owned-1k` 用于隔离 recorder 自身。
- `replay-read-1k` 读取 `record-owned-1k` 生成的会话。单独运行前必须先跑默认套件。
- owned 和 1 KiB 场景的 p50 受计时开销影响最大，回归看 p95/p99 和端到端。结论以吞吐和端到端时间为主。

## 基线

测量时间 2026-11-29。环境是 WSL2 Linux 6.6.87.2，Intel Core Ultra 7 265KF，20 vCPU，GCC 11.4.0，Release，输出目录在 `/mnt/d` 的 9p 挂载上，不是原生 ext4。这里的数字用于同一环境的回归比较，不能跨机器或跨文件系统比较。

每个场景跑 5 次取中位数。表中只给端到端的 min-max；submit、p99 和 stop 的范围见测量机的 `final2-*.csv`。`submit MiB/s` 是提交阶段，`e2e MiB/s` 是提交加停止。owned 的提交阶段只做队列转移，提交吞吐列打印 `-`，以 e2e 为准。overload 的吞吐数字没有意义，看接受和拒绝计数。

| 场景 | submit MiB/s 中位数 | p99 µs 中位数 | stop ms 中位数 | e2e MiB/s 中位数 (min-max) | 限流点 |
|---|---|---|---|---|---|
| record-copy-1k | 1711.01 | 2.85 | 71.47 | 235.70 (195.79-236.52) | 提交是 memcpy 加队列锁；停止受单写线程和文件写入限制（推断）。strace 时间占比 futex 65%、write 25%，futex 未拆分为生产者等待和写线程等待 |
| record-owned-1k | - | 0.79 | 73.92 | 256.36 (250.64-269.31) | 提交只做队列转移；端到端由单写线程和 9p 文件写入限制（推断） |
| record-owned-64k | - | 0.63 | 201.27 | 310.33 (260.01-329.64) | 单写线程和块写入（推断） |
| runtime-mock-1k | 925.63 | - | 40.02 | 193.10 (160.30-197.64) | mock 生成加单写线程；strace 显示 write 35%、futex 27% |
| replay-read-1k | 324.95 | - | 0 | 324.95 (220.99-345.23) | 上游 reader 解析和内存分配（推断）；submit 列是读取阶段 |
| sync-stop-1k | - | 3.52 | 19.34 | 98.84 (77.74-101.40) | 走 owned 加 `Sync` 持久化；端到端受 fsync 限制（推断） |
| overload | 不适用 | 0.13 | 11.42 | 不适用 | 1 MiB 队列满后的拒绝路径；5 次都是 2 接受、998 拒绝 |

`record-copy-1k` 和 `runtime-mock-1k` 各做过一次不进入表格的 strace 剖析，用来确认限流点。`perf` 在 WSL 里不可用，所以没有硬件计数器。标为“推断”的限流点来自代码路径和 syscall 分布，不是完整剖析。

结论模板：在这台机器、Release、单写线程、1 KiB 消息、32 MiB 队列、9p 文件系统下，submit 吞吐中位数 1711.01 MiB/s，p99 提交延迟 2.85 µs，端到端 235.70 MiB/s，候选限流点在停止阶段的单写线程和文件写入（推断）。

原始 5 次 CSV 在测量机的 `build/bench/final2-*.csv`，不进仓库。

`record-copy-1k` 的 p99 在 5 次里有一次 14.34 µs，其余在 2.51 到 2.99 µs。这种抖动说明单次数字不可用于回归判断，回归要看同一环境的 5 次中位数和范围。

## ROS 2 对比

仅 Jazzy 构建。`ros2_bench` 提供合成发布者和自研 `ros2_source` 录制模式，`ros2_compare.sh` 用同一个发布程序分别跑自研路径和 rosbag2 mcap 录制。

### 构建

```sh
source /opt/ros/jazzy/setup.bash
cmake -S . -B build/jazzy -DBUILD_TESTING=ON \
  -DROBOT_MCAP_WITH_ROS2=ON -DROBOT_MCAP_BUILD_BENCHMARKS=ON \
  -DCMAKE_BUILD_TYPE=Release \
  -DFETCHCONTENT_SOURCE_DIR_FOXGLOVE_MCAP=<pinned mcap checkout>
cmake --build build/jazzy -j 8
```

### 运行

```sh
bash benchmarks/ros2_compare.sh \
  build/jazzy/plugins/ros2_jazzy/robot_mcap_ros2_bench \
  build/jazzy/plugins/ros2_jazzy/librobot_mcap_ros2_source.so \
  build/jazzy/ros2-bench 1024 2000 5
```

参数依次是 payload 字节数、发布速率和持续秒数。脚本先跑自研路径，再用同一个发布程序跑 rosbag2。每档负载重复 5 次，下表是中位数。

### 方法

- 发布者是 `std_msgs/msg/UInt8MultiArray`，固定 payload 和速率，等订阅者就绪后开始。
- 两边用同一个发布程序、topic、payload 和速率，各起一次发布进程；发布端记录实际发布数和耗时。
- 自研停止时间从 `runtime.stop()` 到 `metadata.yaml` 写完。rosbag2 从 `SIGINT` 到进程退出。两者都包含收尾，但运行时不同。
- 单 topic 表和实际画像的默认 QoS 都是 reliable、depth 10，作为录制器的对照。真实相机和雷达常用 best_effort；把 `camera_topic`/`lidar_topic` 里的 `reliable` 改成 false 可测实际 QoS。
- 一次 best-effort 试跑显示这个画像在 WSL 的 9p 输出上不可行：自研只录到 3 帧相机、0 帧雷达，rosbag2 的相机和雷达都是 0，关节和底盘正常。实际机器人如果使用 best-effort 传感器，需要先降低分辨率、点数或速率。
- 自研队列 64 MiB；rosbag2 Jazzy 默认 cache 100 MiB，双缓冲约 200 MiB。自研日志的 received 等于 recorded，说明丢包发生在 DDS 侧；rosbag2 没有 received 计数。
- 环境是 WSL2 Ubuntu 24.04 Jazzy，GCC 13.3，Release，Fast DDS（构建默认，环境未覆盖 `RMW_IMPLEMENTATION`），输出在 `/mnt/d` 的 9p 挂载上。每次运行的 `env.txt` 记录 build type、RMW、编译器、git 版本、二进制 SHA 和 CPU 数。

### 结果

| 负载 | 实现 | 发布 | 录制 | 丢弃 | payload MiB/s | MCAP bytes | session bytes | stop ms 中位数 (min-max) |
|---|---|---|---|---|---|---|---|---|
| 1 KiB / 2 kHz | 自研 | 10,000 | 10,000 | 0 | 1.95 | 10,876,427 | 10,879,099 | 25.8 (19.0-27.8) |
| 1 KiB / 2 kHz | rosbag2 | 10,000 | 10,000 | 0 | 1.95 | 10,879,714 | 10,881,012 | 36.5 (33.2-37.9) |
| 64 KiB / 2 kHz | 自研 | 10,000 | 10,000 | 0 | 125.0 | 656,086,685 | 656,089,358 | 26.9 (22.9-29.3) |
| 64 KiB / 2 kHz | rosbag2 | 10,000 | 10,000 | 0 | 125.0 | 656,120,254 | 656,121,552 | 35.2 (30.7-36.7) |

### 结论和限制

- 两档负载两边都录满 10,000 条，零丢弃。这组数据没有找到录制器的上限，也不能说明更高负载下的差异。
- 文件大小差异在 0.04% 以内，来自 MCAP 头、索引和元数据，不构成实际差异。
- 停止口径不同。自研是 `runtime.stop()` 加 metadata 写入，rosbag2 是 `SIGINT` 到进程退出。表格只记录各自收尾时间，不能据此比较倍数。
- 自研在负载结束后最多还会空闲约 15 秒，录制窗口是 20 秒；rosbag2 空闲 2 秒。停止时间都在空闲之后测量，所以空闲差不进入数字，但收尾边界仍不同。
- 没有测 CPU 和峰值内存，也没有找单 topic 的精确丢包阈值。162.43 MiB/s 的实际画像见下节。
- 原始日志在测量机的 `build/jazzy/ros2-bench-5/` 和 `build/jazzy/ros2-bench-5-large/`，不进仓库。

### 实际机器人画像

`PROFILE=realistic` 使用 10 个 topic。topic、几何、关节数、速率和 QoS 都在 `realistic_topics()`；脚本通过 `ros2_bench list-topics` 读取同一份 topic 列表，不再复制一份。

| topic | 类型 | 速率 | 单条 payload | QoS |
|---|---|---|---|---|
| 5 路相机 `/camera/{front_left,front_right,left,right,rear}` | `sensor_msgs/msg/Image` | 每路 30 Hz | 921,600 | reliable depth 10 |
| 左右臂 `/arm/{left,right}/joint_states` | `sensor_msgs/msg/JointState` | 每路 100 Hz | 约 232 | reliable depth 10 |
| 底盘 `/chassis/odom` | `nav_msgs/msg/Odometry` | 50 Hz | 约 768 | reliable depth 10 |
| 前后雷达 `/lidar/{front,rear}` | `sensor_msgs/msg/PointCloud2` | 每路 10 Hz | 1,600,000 | reliable depth 10 |
| 合计 | | 420 msg/s | 162.43 MiB/s | |

```sh
PROFILE=realistic ALLOW_DROP=1 bash benchmarks/ros2_compare.sh \
  build/jazzy/plugins/ros2_jazzy/robot_mcap_ros2_bench \
  build/jazzy/plugins/ros2_jazzy/librobot_mcap_ros2_source.so \
  build/jazzy/ros2-bench-real 1 1 5
```

realistic 模式忽略第 4、5 个参数。`ALLOW_DROP=1` 用于超过零丢包能力的画像；默认情况下有丢包会非零退出。

5 次中位数：

| 实现 | 发布 | 录制 (min-max) | 丢弃 (min-max) | payload MiB/s | MCAP bytes | session bytes | stop ms 中位数 (min-max) |
|---|---|---|---|---|---|---|---|
| 自研 | 2,100 | 2,087 (2,072-2,090) | 13 (10-28) | 162.43 | 839,315,488 | 839,327,190 | 30.2 (25.1-35.6) |
| rosbag2 | 2,100 | 2,082 (2,053-2,085) | 18 (15-47) | 162.43 | 835,426,692 | 835,434,735 | 38.1 (37.0-39.7) |

- 这个画像在 WSL 的 9p 输出上超过零丢包能力，丢的几乎都是相机帧。5 次里 run-2 自研前雷达丢 1 条，run-5 rosbag2 前雷达丢 1 条；关节和底盘完整。
- 中位数上自研录得略多、丢得略少，但两级区间重叠。自研丢 10-28 条，rosbag2 丢 15-47 条，不构成稳定优势，也不是吞吐上限结论。
- rosbag2 的 MCAP 更小，是因为它少录了消息，不能直接当开销差异。
- 停止口径与上面的单 topic 表相同，不能比倍数。
- 原始日志在 `build/jazzy/ros2-bench-5-real/`，不进仓库。
- 单 topic 和实际画像的数字来自同一个 Release 二进制，`bench_sha256=281b72c1ea1b...`。每组 run 的 `env.txt` 记录 bench 和 module SHA；脚本 SHA 从当前版本开始记录。

## 暂不覆盖

- 精确的 ROS 2 丢包阈值（125 MiB/s 零丢包，162.43 MiB/s 实际画像开始丢相机帧）和 DDS 实现矩阵。
- ROS 2 录制路径的 CPU 和峰值内存。
- 压缩、分卷、Chunk 大小和 CRC。

## Humble 本机对照

适配层支持 ROS Humble 的消息 CMake targets、version 5 metadata 和 QoS YAML。
Humble 的 GenericSubscription 不提供 MessageInfo，因此自研路径使用接收入口时间，
publish_time 回填并写入时间旁路；这与 Jazzy 路径的开销不同。

在 source `/opt/ros/humble/setup.bash` 后，按上面的 Release 构建步骤启用 ROS，
将构建目录替换为 `build/humble`。Humble 兼容层额外依赖 `rosbag2_transport`，
用于官方 QoS 序列化。集成测试包含 `ros2 bag info/play` 和独立载荷核对。

```sh
export ROS_LOG_DIR=/tmp/robot-mcap-humble-logs
export ROS_DOMAIN_ID=173
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
bash benchmarks/ros2_repeat.sh build/humble build/humble/new-comparison 5
```

重复脚本要求输出目录不存在，依次测 64 KiB / 2 kHz 和十 topic 画像，每档 5 秒，
逐轮交替两边先后顺序。允许丢包以保留完整对照结果，查看每个日志末尾的 rec/drop 列。
它比较当前配置的完整录制链路，不测纯存储极限、CPU/RSS 或长期稳定性。
本次本机测量见 [Humble 报告](../docs/reports/2026-11-30-humble-comparison.md)。

## 无 DDS 的直接存储对照

Humble Release 构建开启 benchmark 后会生成 `robot_mcap_storage_compare`。
它直接比较 `McapFile` 与已安装的 MCAP storage 插件，不包含 Recorder 队列或 DDS。

```sh
python3 benchmarks/storage_repeat.py \
  build/humble-verified/plugins/ros2_jazzy/robot_mcap_storage_compare \
  build/storage-comparison/new-formal --mib 4096 --rounds 5
```

每次输出目录必须不存在。统一 1 MiB chunk、无压缩、CRC 和索引；输出逐条读回，
验证载荷、时间戳、顺序及实际 chunk CRC。计时包括打开至关闭，fsync 模式额外同步数据文件。
CSV 记录吞吐、写入/收尾分段、CPU 秒、读回前峰值 RSS。验证成功后删除该次数据文件，保留 CSV。
`--ablation` 只关闭 rosbag2 chunk CRC，用于原因诊断，不能与 CRC 开启的结果直接评胜负。
本机结果及依赖版本限制见 [直接存储报告](../docs/reports/2026-11-30-storage-comparison.md)。

## 持续 ROS 负载筛查

```sh
export ROS_LOG_DIR=/tmp/robot-mcap-humble-logs
export ROS_DOMAIN_ID=175
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
bash benchmarks/ros2_scan.sh build/humble-verified build/storage-comparison/new-scan 60
```

64 KiB 消息，按 2000/4000/8000 Hz 各测一组双方配对，属于筛查，不能作为五轮确认的零丢包上限。
发布端退出前等待 ACK；读回反序列化每条消息，检查序号缺失、重复及 payload 损坏。
双方统一 chunk/CRC/索引，无压缩。rosbag2 cache 设为每缓冲 32 MiB（双缓冲约 64 MiB），
自研队列预算为 64 MiB；容器、在途消息和 MCAP buffer 的成本不同，不表示 RSS 完全相同。
每档保留录制产物，需要约数十 GiB 空间。单 topic 比较脚本支持
`VERIFY_PAYLOAD=1`、`STORAGE_CONFIG=<yaml>`、`CACHE_BYTES=<bytes>`。

## 相同 MCAP 版本对照

使用 `benchmarks/same_mcap/build.sh` 从本地 rosbag2 的 0.15.16 tag 导出原版 Humble 插件，
在项目内构建依赖相同 MCAP 的独立 overlay。不会覆盖系统插件。构建及运行命令、
加载证明和五轮结果见 [同版报告](../docs/reports/2026-11-30-same-mcap-comparison.md)。
`ROBOT_MCAP_BENCH_EXPECT_LIBRARY=mcap-cpp/2.2.0` 会在逐条读回前验证实际文件版本。
