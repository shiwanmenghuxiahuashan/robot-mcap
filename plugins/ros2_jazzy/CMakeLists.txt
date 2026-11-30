# ROS 2 Jazzy 适配子目录，只由顶层 ROBOT_MCAP_WITH_ROS2=ON 进入（见根 CMakeLists.txt）。
# 支持已 source 的 Humble 或 Jazzy 环境。
# 产物：宿主侧 adapter 静态库、可 dlopen 的 ros2_source 模块，以及可选的 benchmark 和测试。
# 核心 robot_mcap 不反向依赖这里；依赖方向见 docs/architecture/module-layout.md。

# 依赖在入口一次性查找。消息包供 benchmark 和测试构造负载，adapter 本身只用
# rclcpp、rosbag2_storage 和 ament_index_cpp。
find_package(rclcpp REQUIRED)
find_package(rosbag2_storage REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(nav_msgs REQUIRED)

foreach(message_package std_msgs geometry_msgs sensor_msgs nav_msgs)
  if(NOT TARGET ${message_package}::${message_package})
    add_library(${message_package}::${message_package} INTERFACE IMPORTED)
    set_target_properties(${message_package}::${message_package} PROPERTIES
      INTERFACE_LINK_LIBRARIES "${${message_package}_TARGETS}")
  endif()
endforeach()
if(rosbag2_storage_VERSION VERSION_LESS "0.26")
  find_package(rosbag2_transport REQUIRED)
  add_compile_definitions(ROBOT_MCAP_ROS2_HUMBLE)
endif()

# 宿主侧适配库：QoS 转换、诊断、已安装 .msg/.idl 的 schema 展开和 metadata.yaml 生成。
# 订阅逻辑和插件入口不在这里，而在下面的 ros2_source.cpp。
add_library(robot_mcap_ros2_adapter STATIC
  ros2_adapter.cpp
  ros2_schema.cpp
  ros2_metadata.cpp
)
# PUBLIC：ros2_adapter.hpp 暴露 rclcpp::QoS 等类型，benchmark 和测试要拿到同一份头文件。
target_include_directories(robot_mcap_ros2_adapter PUBLIC ${CMAKE_CURRENT_SOURCE_DIR})
# PUBLIC：bench 和测试链接 adapter 时就继承 rclcpp、rosbag2 等依赖。
target_link_libraries(robot_mcap_ros2_adapter PUBLIC
  robot_mcap
  robot_mcap_upstream
  rclcpp::rclcpp
  rosbag2_storage::rosbag2_storage
  ament_index_cpp::ament_index_cpp
)
if(rosbag2_storage_VERSION VERSION_LESS "0.26")
  target_link_libraries(robot_mcap_ros2_adapter PUBLIC rosbag2_transport::rosbag2_transport)
endif()
target_compile_features(robot_mcap_ros2_adapter PUBLIC cxx_std_17)
# adapter 会被链进 SHARED 的 ros2_source 模块，必须位置无关。
set_target_properties(robot_mcap_ros2_adapter PROPERTIES POSITION_INDEPENDENT_CODE ON)

# 原生插件模块：实现 robot_mcap_plugin_module_v1 入口，运行时由
# PluginRuntime::load_plugin_module() dlopen，因此必须是 SHARED。
add_library(robot_mcap_ros2_source SHARED ros2_source.cpp)
target_link_libraries(robot_mcap_ros2_source PRIVATE
  robot_mcap_ros2_adapter
  robot_mcap
  rclcpp::rclcpp
  ament_index_cpp::ament_index_cpp
)
set_target_properties(robot_mcap_ros2_source PROPERTIES POSITION_INDEPENDENT_CODE ON)

if(ROBOT_MCAP_BUILD_BENCHMARKS)
  if(rosbag2_storage_VERSION VERSION_LESS "0.26")
    add_executable(robot_mcap_storage_compare ${PROJECT_SOURCE_DIR}/benchmarks/storage_compare.cpp)
    target_link_libraries(robot_mcap_storage_compare PRIVATE
      robot_mcap robot_mcap_upstream rosbag2_storage::rosbag2_storage)
  endif()
  # ros2_bench 提供合成发布者和自研录制模式，由 benchmarks/ros2_compare.sh 调用；
  # 开关在顶层定义、本子目录只读取；benchmark 不注册 CTest。
  add_executable(robot_mcap_ros2_bench
    ${PROJECT_SOURCE_DIR}/benchmarks/ros2_bench.cpp)
  target_link_libraries(robot_mcap_ros2_bench PRIVATE
    robot_mcap_ros2_adapter
    robot_mcap
    robot_mcap_upstream
    rclcpp::rclcpp
    std_msgs::std_msgs
    sensor_msgs::sensor_msgs
    nav_msgs::nav_msgs
    Threads::Threads
  )
  # 保证 ros2_source 模块和 bench 一起产出：脚本会把 .so 路径作为参数传给 bench。
  add_dependencies(robot_mcap_ros2_bench robot_mcap_ros2_source)
endif()

if(BUILD_TESTING)
  # 真实 Jazzy 集成测试：schema 展开、topic 诊断、metadata.yaml、ros2 bag info/play
  # 和独立订阅端核对。测试源在插件目录之外，所以用 PROJECT_SOURCE_DIR 定位。
  add_executable(ros2_record_replay_test
    ${PROJECT_SOURCE_DIR}/tests/ros2_jazzy/record_replay_test.cpp)
  target_link_libraries(ros2_record_replay_test PRIVATE
    robot_mcap_ros2_adapter
    robot_mcap
    robot_mcap_upstream
    rclcpp::rclcpp
    std_msgs::std_msgs
    geometry_msgs::geometry_msgs
    Threads::Threads
  )
  # 测试直接 include "ros2_adapter.hpp"。
  target_include_directories(ros2_record_replay_test PRIVATE ${CMAKE_CURRENT_SOURCE_DIR})
  # 测试运行时 dlopen 该模块，先构建它。
  add_dependencies(ros2_record_replay_test robot_mcap_ros2_source)
  # 参数依次是模块 .so 和构建目录下的输出根。COMMAND 里重新 source setup.bash，
  # 让 ctest 不依赖调用者 shell 的环境继承；240 秒覆盖真实 ros2 bag info/play。
  add_test(NAME ros2_record_replay
    COMMAND bash -lc "source /opt/ros/$ENV{ROS_DISTRO}/setup.bash && \"$<TARGET_FILE:ros2_record_replay_test>\" \"$<TARGET_FILE:robot_mcap_ros2_source>\" \"${CMAKE_CURRENT_BINARY_DIR}/ros2_record_replay\"")
  set_tests_properties(ros2_record_replay PROPERTIES TIMEOUT 240)
endif()
