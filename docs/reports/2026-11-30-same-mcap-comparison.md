# 相同 MCAP 版本的直接存储对照：2026-11-30

结论：升级 Humble 插件到项目相同的 MCAP 2.2.0 后，此前约 1.5 倍的吞吐差距基本消失。64 KiB 的差异小于轮间波动；1 KiB Close 有约 4% 的小幅差异，但尚未剖析其来源，不能据此声称自研架构全面更强。

## 方法与加载证明

沿用 [直接存储测试](2026-11-30-storage-comparison.md)：本机 GCC 11.4 Release、ext4，每次 4 GiB，同一 16 MiB payload 池，1 MiB chunk、CRC、索引开启、无压缩。每档交替运行双方各 5 次，计时包括打开、写入、关闭，fsync 额外同步数据文件。开始时机器 load average 1.44 / 1.50 / 1.53，未隔离其他负载。

从本地 rosbag2 仓库的 `0.15.16` tag 导出 Humble 插件，插件 C++ 源码没有修改，使用独立 CMake 包将其与固定 MCAP 提交 `9b4d3e36c7f7742541df33e0cff35c95de6af2a1` 编译。两边都关闭编译期 LZ4/ZSTD 支持。本地 overlay 不覆盖 `/opt/ros/humble`。插件隐藏 MCAP 内部符号并使用 -Bsymbolic，避免与宿主版本相互替换。

LD_DEBUG 试跑证明加载路径是项目内 `build/same-mcap-install/lib/librosbag2_storage_mcap.so`；ldd 确认没有链接系统 libmcap.so。正式 40 个结果全部验证输出 Header library 为 mcap-cpp/2.2.0、实际 chunk CRC、索引、顺序和完整 payload。

## 结果

| 消息 | 模式 | 自研 MiB/s 中位数（范围） | 同版 MCAP Humble MiB/s 中位数（范围） | 自研中位数差异 |
|---|---|---|---|---|
| 1 KiB | close | 2512 (2502–2553) | 2416 (2387–2423) | 3.98% |
| 1 KiB | fsync | 2180 (2097–2277) | 2133 (2093–2186) | 2.19% |
| 64 KiB | close | 3313 (3249–3394) | 3309 (3295–3346) | 0.11% |
| 64 KiB | fsync | 2811 (2707–2882) | 2804 (2784–2833) | 0.26% |

1 KiB Close 的样本范围分离，存在小幅可重复差异；尚未定位是 wrapper、topic 查找、虚调用、校验还是其他实现开销，不能直接归因。fsync 的 1 KiB 范围重叠；64 KiB 两种模式范围均重叠，不支持稳定优势。

## 资源中位数

| 消息 | 模式 | 自研 CPU 秒 | Humble CPU 秒 | 自研 RSS KiB | Humble RSS KiB |
|---|---|---:|---:|---:|---:|
| 1 KiB | close | 1.624 | 1.694 | 27480 | 28044 |
| 1 KiB | fsync | 1.691 | 1.755 | 27604 | 28228 |
| 64 KiB | close | 1.228 | 1.235 | 23348 | 23936 |
| 64 KiB | fsync | 1.290 | 1.287 | 23296 | 23936 |

CPU 计写入与收尾，不含读回；RSS 在读回前采样，含预生成池和加载库，不能当作完整录制器的内存成本。

## 局限与决策

本次仅直接存储层，未运行同版依赖下的 DDS/Recorder 链路；没有得到生产机器人负载的稳定零缺失上限。4 GiB 仍在数秒内完成，Close 包含页缓存，fsync 只同步数据文件，未覆盖完整会话崩溃一致性。MCAP profile 和 schema 元数据差异保持原样；同版依赖不等于所有外围工作完全相同。perf 被内核权限拒绝，1 KiB 小幅差异的瓶颈仍未定位。

当前最有依据的建议是：若主要目标是 ROS 2 录制性能，先评估升级 rosbag2 的 MCAP 依赖；不要把新依赖收益作为维护第二套录制栈的理由。自研是否保留，应继续由非 ROS 接入、会话契约和失败语义需求决定。

## 复现与证据

```sh
bash benchmarks/same_mcap/build.sh \
  /home/mi/projects/p-macp/rosbag2 \
  /tmp/robot-mcap-pinned-perf/cpp/mcap/include \
  build/new-same-mcap
AMENT_PREFIX_PATH="$PWD/build/new-same-mcap/install:$AMENT_PREFIX_PATH" \
ROBOT_MCAP_BENCH_EXPECT_LIBRARY=mcap-cpp/2.2.0 \
python3 benchmarks/storage_repeat.py \
  build/humble-verified/plugins/ros2_jazzy/robot_mcap_storage_compare \
  build/storage-comparison/new-same-version --mib 4096 --rounds 5
```

本次 overlay 在 `build/same-mcap-install/`；正式 CSV、environment.json、overlay.json（源码提交、库 SHA）及 summary.json 在 `build/storage-comparison/same-version/`。加载证明在 `build/storage-comparison/same-loader-proof.log`。全部 40 个输出逐条验证成功；成功验证后的大文件按 benchmark 设计删除。
