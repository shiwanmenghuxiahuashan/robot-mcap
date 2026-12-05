cmake_minimum_required(VERSION 3.22)
project(robot_mcap LANGUAGES CXX)

# 顶层构建入口。robot_mcap 静态库是核心，不依赖 ROS 或压缩库；ROS 2 适配由
# ROBOT_MCAP_WITH_ROS2 打开，benchmark 由 ROBOT_MCAP_BUILD_BENCHMARKS 打开，默认都关闭。
# 测试只在 BUILD_TESTING（CTest 默认 ON）时注册；benchmark 目标不注册进 CTest。

# include(CTest) 定义 BUILD_TESTING，下面的测试目标和 add_test 都由它控制。
include(CTest)
# 固定上游 MCAP 版本并定义 robot_mcap_upstream 接口目标。首次配置需要网络；
# 离线构建传 -DFETCHCONTENT_SOURCE_DIR_FOXGLOVE_MCAP=<同提交的 checkout> 跳过下载。
include(cmake/Dependencies.cmake)

# 写线程和测试直接使用 std::thread；Threads::Threads 提供平台相关的链接参数。
find_package(Threads REQUIRED)

# 源码按业务模块分组。common、io、mcap 是技术支撑模块，其余目录按业务能力命名。
# 私有头通过 PRIVATE src 根目录包含。
# 所有模块编译进一个静态库：当前没有循环依赖，模块边界由 include 规则和评审守住，
# 不拆成多个 CMake target（理由见 docs/architecture/module-layout.md）。
add_library(robot_mcap STATIC
  # common
  src/common/sha256.cpp
  src/common/text.cpp

  # io / mcap
  src/io/io.cpp
  src/mcap/mcap_file.cpp
  src/mcap/mcap_vendor.cpp

  # session
  src/session/documents.cpp
  src/session/session_artifacts.cpp

  # plugin_runtime
  src/plugin_runtime/dependency_resolution.cpp
  src/plugin_runtime/descriptor_rules.cpp
  src/plugin_runtime/plugin_runtime.cpp
  src/plugin_runtime/scope.cpp
  src/plugin_runtime/context.cpp
  src/plugin_runtime/service_registry.cpp
  src/plugin_runtime/native_module.cpp

  # recorder
  src/recorder/message_rules.cpp
  src/recorder/recorder.cpp
  src/recorder/recorder_writer.cpp

  # recording_flow
  src/recording_flow/recording_flow.cpp
  src/recording_flow/prechecks.cpp
  src/recording_flow/recording_flow_plugin.cpp
)
# PUBLIC：包含 robot_mcap 公共头的使用方也按 C++17 编译。
target_compile_features(robot_mcap PUBLIC cxx_std_17)
# include/ 是稳定的公共头契约；src/ 只给库内部实现使用，不向外传播。
target_include_directories(robot_mcap PUBLIC include PRIVATE src)
# 静态库会被链进 SHARED 的测试插件和 ros2_source 模块，必须位置无关。
set_target_properties(robot_mcap PROPERTIES POSITION_INDEPENDENT_CODE ON)
# 上游 MCAP 是 header-only；Threads 给写线程，dl 给插件模块的 dlopen/dlsym。
# PRIVATE 只限制头文件传播，静态库的链接依赖仍会传给最终可执行文件。
target_link_libraries(robot_mcap PRIVATE
  robot_mcap_upstream Threads::Threads ${CMAKE_DL_LIBS})

# 测试二进制都把当前构建目录作为第一个参数，用于创建临时会话；fixture 只读。
# TIMEOUT 防止停止协议或插件等待在回归时无限挂起。
if(BUILD_TESTING)
  # 上游 writer/reader 往返：schema、原始载荷、时间戳和非法输入，只依赖核心和上游头。
  add_executable(mcap_roundtrip_test tests/mcap_roundtrip_test.cpp)
  target_link_libraries(mcap_roundtrip_test PRIVATE robot_mcap robot_mcap_upstream)
  add_test(NAME mcap_roundtrip COMMAND mcap_roundtrip_test "${CMAKE_CURRENT_BINARY_DIR}")
  set_tests_properties(mcap_roundtrip PROPERTIES TIMEOUT 60)

  # 队列满、停止边界、复制/所有权生命周期，以及写入、收尾、同步和清单失败。
  # 第二个参数是 session-v1 只读样例，用来对照时间旁路的字节。
  add_executable(recorder_lifecycle_test tests/recorder_lifecycle_test.cpp)
  target_link_libraries(recorder_lifecycle_test
    PRIVATE robot_mcap robot_mcap_upstream Threads::Threads)
  target_include_directories(recorder_lifecycle_test PRIVATE tests)
  add_test(NAME recorder_lifecycle
    COMMAND recorder_lifecycle_test "${CMAKE_CURRENT_BINARY_DIR}"
            "${CMAKE_CURRENT_SOURCE_DIR}/tests/fixtures/session-v1")
  set_tests_properties(recorder_lifecycle PROPERTIES TIMEOUT 120)

  # 两个原生插件模块由 runtime 在测试里 dlopen：正常模块导出
  # robot_mcap_plugin_module_v1，bad 模块故意声明不支持的 ABI 版本。
  add_library(robot_mcap_test_plugin SHARED tests/plugin_test_module.cpp)
  target_link_libraries(robot_mcap_test_plugin PRIVATE robot_mcap)
  target_include_directories(robot_mcap_test_plugin PRIVATE tests)

  add_library(robot_mcap_test_bad_plugin SHARED tests/plugin_test_bad_module.cpp)
  target_link_libraries(robot_mcap_test_bad_plugin PRIVATE robot_mcap)
  target_include_directories(robot_mcap_test_bad_plugin PRIVATE tests)

  # 插件运行时：依赖排序、重复/版本/循环检测、apply/activate 回滚、逆序关闭和模块卸载。
  # 两个 TARGET_FILE 参数把模块绝对路径传进去，add_dependencies 保证 .so 先构建。
  add_executable(plugin_runtime_test tests/plugin_runtime_test.cpp)
  target_link_libraries(plugin_runtime_test
    PRIVATE robot_mcap robot_mcap_upstream Threads::Threads)
  target_include_directories(plugin_runtime_test PRIVATE tests)
  add_dependencies(plugin_runtime_test robot_mcap_test_plugin robot_mcap_test_bad_plugin)
  add_test(NAME plugin_runtime
    COMMAND plugin_runtime_test "${CMAKE_CURRENT_BINARY_DIR}"
            "$<TARGET_FILE:robot_mcap_test_plugin>"
            "$<TARGET_FILE:robot_mcap_test_bad_plugin>")
  set_tests_properties(plugin_runtime PROPERTIES TIMEOUT 120)

  # 不依赖 ROS 的完整路径：录制、读回、重放和 PluginRuntime 装配。
  add_executable(record_replay_test tests/record_replay_test.cpp)
  target_link_libraries(record_replay_test
    PRIVATE robot_mcap robot_mcap_upstream Threads::Threads)
  target_include_directories(record_replay_test PRIVATE tests)
  add_test(NAME record_replay COMMAND record_replay_test "${CMAKE_CURRENT_BINARY_DIR}")
  set_tests_properties(record_replay PROPERTIES TIMEOUT 120)
endif()

# benchmark 单独构建、手动运行，不注册 CTest；数字只接受 Release（benchmarks/README.md）。
option(ROBOT_MCAP_BUILD_BENCHMARKS "Build benchmark executables" OFF)

# 打开后要求当前环境已 source Jazzy，子目录里的 find_package(REQUIRED) 依赖它。
# 必须在本文件定义、且在 add_subdirectory 之前，plugins/ros2_jazzy 会读取这个变量。
option(ROBOT_MCAP_WITH_ROS2 "Build the ROS 2 Jazzy adapter and tests" OFF)
if(ROBOT_MCAP_WITH_ROS2)
  add_subdirectory(plugins/ros2_jazzy)
endif()

# 可运行的教学示例，按层拆成四个可执行文件，不注册 CTest。
# 必须在 ROS 插件子目录之后加入，04 示例依赖那里的 adapter 和原生模块 target。
option(ROBOT_MCAP_BUILD_EXAMPLES "Build runnable examples" OFF)
if(ROBOT_MCAP_BUILD_EXAMPLES)
  add_subdirectory(examples)
endif()

if(ROBOT_MCAP_BUILD_BENCHMARKS)
  # core_bench 复用 tests/support 的 mock 和会话读回代码，所以把 tests 加进 include 路径。
  add_executable(robot_mcap_core_bench benchmarks/core_bench.cpp)
  target_link_libraries(robot_mcap_core_bench
    PRIVATE robot_mcap robot_mcap_upstream Threads::Threads)
  target_include_directories(robot_mcap_core_bench PRIVATE tests)
  # 多配置生成器下 CMAKE_BUILD_TYPE 为空；构建类型用 $<CONFIG> 注入，输出头部可见。
  target_compile_definitions(robot_mcap_core_bench
    PRIVATE ROBOT_MCAP_BENCH_BUILD_TYPE="$<CONFIG>")
endif()
