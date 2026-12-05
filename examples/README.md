# robot-mcap 可运行示例

这四个程序按依赖顺序拆开。每个程序只增加一层概念。01、03、04 会写出一个可以检查的会话目录，02 只读回 01 的结果。建议先跑起来，再回头读源码和公共头。

| 示例 | 增加的概念 | 产物 |
|---|---|---|
| `01_core_record` | `Recorder` 的五个动作 | 一个 5 条消息的会话 |
| `02_read_session` | 独立读取端 | 打印 01 的清单、通道和每条消息 |
| `03_plugin_runtime` | 插件装配和依赖排序 | 一个由数据源插件写入的会话 |
| `04_ros2_record` | 真实 ROS 2 数据源 | 带 `metadata.yaml` 的 rosbag2 会话 |

## 前置条件

- 核心示例需要 WSL Ubuntu 22.04、CMake 3.22 或更高、支持 C++17 的编译器。仓库验证过 GCC 11.4。
- `04_ros2_record` 需要 Ubuntu 24.04 和 ROS 2 Jazzy。每次构建前先 `source /opt/ros/jazzy/setup.bash`。
- 首次配置会从 GitHub 拉取固定提交的 Foxglove MCAP。离线环境给 CMake 传 `-DFETCHCONTENT_SOURCE_DIR_FOXGLOVE_MCAP=<同提交的 checkout>`，细节见[仓库 README](../README.md#build-and-test)。
- 示例默认不构建。构建时加 `-DROBOT_MCAP_BUILD_EXAMPLES=ON`。

## 构建核心示例

在仓库根目录执行：

```sh
cmake -S . -B build/core -DBUILD_TESTING=ON -DROBOT_MCAP_BUILD_EXAMPLES=ON
cmake --build build/core
```

生成三个程序：

```text
build/core/examples/01_core_record
build/core/examples/02_read_session
build/core/examples/03_plugin_runtime
```

## 运行核心示例

三个程序都接收一个输出根目录。按顺序运行：

```sh
./build/core/examples/01_core_record /tmp/rm-examples
./build/core/examples/02_read_session /tmp/rm-examples
./build/core/examples/03_plugin_runtime /tmp/rm-examples
```

每一步的预期结果：

1. `01_core_record` 打印 5 条提交记录和一行 `stop: file_state=finalized ... ok=true`，最后打印 `/tmp/rm-examples/01-core/session`。退出码为 0。
2. `02_read_session` 先打印 `manifest.json` 原文，再打印 1 个通道和 5 条消息，最后一行是 `read 5 messages from ...`。消息的 `data=` 是载荷前 12 字节的十六进制。
3. `03_plugin_runtime` 依次打印 `source apply`、`source activate`、`runtime running` 和清单字段，最后打印 `/tmp/rm-examples/03-plugin/session`。清单里 `accepted` 和 `finalized_messages` 都是 4。

01 和 03 会删除自己上一次的会话目录，重复运行不需要手动清理。02 只读回 01 的结果。输出根目录不存在时，01 和 03 会自动创建；02 不会。

## 构建并运行 ROS 2 示例

在 WSL Ubuntu 24.04 中执行：

```sh
source /opt/ros/jazzy/setup.bash
cmake -S . -B build/jazzy -DBUILD_TESTING=ON -DROBOT_MCAP_WITH_ROS2=ON \
  -DROBOT_MCAP_BUILD_EXAMPLES=ON
cmake --build build/jazzy --target 04_ros2_record
```

`04_ros2_record` 依赖原生模块 `robot_mcap_ros2_source`，CMake 会先构建它。

```sh
./build/jazzy/examples/04_ros2_record /tmp/rm-examples-ros2
ros2 bag info /tmp/rm-examples-ros2/04-ros2/session
```

程序打印 `recorded 5 messages on /example/int`、会话路径和 `metadata.yaml` 路径。`ros2 bag info` 应显示 `/example/int`、`std_msgs/msg/Int32` 和 `Count: 5`。

04 也会删除自己上一次的会话目录；想保留旧会话就先换一个输出根目录。

程序默认使用编译时写入的模块路径。要换模块，把路径作为第二个参数传入：

```sh
./build/jazzy/examples/04_ros2_record /tmp/rm-examples-ros2 /path/to/librobot_mcap_ros2_source.so
```

## 示例与源码对照

| 示例 | 源码 | 主要公共头 | 配套文档 |
|---|---|---|---|
| 01 | `examples/01_core_record.cpp` | `include/robot_mcap/types.hpp`、`include/robot_mcap/recorder.hpp` | [使用教程](../docs/tutorials/best-practices.md)第 1 到 3 章，[会话契约](../docs/contracts/session-v1.md)第 1、2、4 节 |
| 02 | `examples/02_read_session.cpp` | 上游 `mcap/reader.hpp` | [会话契约](../docs/contracts/session-v1.md)第 2、4 节 |
| 03 | `examples/03_plugin_runtime.cpp` | `include/robot_mcap/plugin_runtime.hpp`、`include/robot_mcap/recording_flow.hpp` | [使用教程](../docs/tutorials/best-practices.md)第 4、5 章，[模块布局](../docs/architecture/module-layout.md)的插件装配链 |
| 04 | `examples/04_ros2_record.cpp` | `plugins/ros2_jazzy/ros2_adapter.hpp` | [使用教程](../docs/tutorials/best-practices.md)第 6 章，仓库 README 的 ROS 2 小节 |

C++ 语法和所有权问题看[分章节教程](../docs/tutorials/modern-cpp-robot-mcap.md)。示例用到的 `Status`、移动语义和 RAII 在第 2 到 4 章。

## 建议阅读顺序

1. 运行 `01_core_record`，读 `include/robot_mcap/recorder.hpp`。对照输出看 `StopResult` 的四个字段。
2. 运行 `02_read_session`，读 `docs/contracts/session-v1.md` 的产物和清单章节。确认读取端不依赖本仓库的写入代码。
3. 运行 `03_plugin_runtime`，读 `include/robot_mcap/plugin_runtime.hpp` 和 `recording_flow.hpp`。在源码里找到 `apply()` 和 `activate()` 的调用顺序。
4. 运行 `04_ros2_record`，读 `plugins/ros2_jazzy/ros2_adapter.hpp` 和你自己的 `04_ros2_record.cpp`。对照 `ros2 bag info` 的输出看 `metadata.yaml`。
5. 回到[使用教程](../docs/tutorials/best-practices.md)的“已知限制”和“上线检查清单”，确认示例省略了哪些生产检查。

## 练习

1. 给 `01_core_record` 增加第二个通道 `/demo/status`，把它的 `publish_time_policy` 设成 `PerMessage`，提交 2 条带 `publish_time_ns` 的消息。默认策略是 `LogTimeOnly`，带发布时间会被拒绝。预期清单里 `channels` 有两项，`accepted` 为 7。`02_read_session` 会打印 2 个通道和 7 条消息，把 `if (count != 5)` 里的 5 改成 7 才能以 0 退出。
2. 保持 `queue_byte_limit` 为 1 MiB，再提交一条 2 MiB 的消息。预期 `SubmitResult::error` 为 `QueueFull`，清单的 `statistics.rejected` 为 1。单条消息超过整个队列预算，无论写线程多快都会被拒绝。记得记录这次拒绝并继续调用 `stop()`。
3. 把 `01_core_record` 的 `options.durability` 改成 `DurabilityMode::Sync`。预期 `stop` 行的 `durability=confirmed`。在 Windows 上目录同步会失败，这个练习只在 WSL 做。
4. 把 `03_plugin_runtime` 的 `submit_copy` 改成 `submit_owned`。预期清单的 `accepted` 仍是 4。两条路径只在载荷所有权上不同。
5. 把 `04_ros2_record` 的发布者改成 `std_msgs::msg::Int64`，同时保留配置里的 `Int32`。预期 `runtime.start()` 失败，错误信息包含 `topic type conflict`。required topic 的类型冲突会让预检直接拒绝启动。这个失败会在启动前删除上一次的会话，所以做完练习 5 后先改回 `Int32` 重新录一遍，或者换一个输出根目录，再做练习 6。
6. 回放 04 的会话。在新终端里先 `source /opt/ros/jazzy/setup.bash`，再执行 `ros2 topic echo /example/int std_msgs/msg/Int32`。然后在第一个终端执行 `ros2 bag play /tmp/rm-examples-ros2/04-ros2/session`。预期依次看到 `data: 1` 到 `data: 5`。Jazzy 的 `ros2 topic echo` 不带类型时会在没有发布者时直接退出，所以这里显式给出类型。
