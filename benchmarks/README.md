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

## 暂不覆盖

- ROS 2 和 DDS 吞吐。现有 `ros2_record_replay` 只验证正确性。
- rosbag2 storage plugin 对比。
- 压缩、分卷、Chunk 大小和 CRC。
- CPU 和峰值内存。
