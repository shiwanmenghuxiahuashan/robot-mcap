# 教学示例：四个独立可执行文件，按层递进。顶层 ROBOT_MCAP_BUILD_EXAMPLES 控制是否进入。
# 示例不注册 CTest。它们是给人按顺序运行和阅读的，失败时自己打印原因。

add_executable(01_core_record 01_core_record.cpp)
target_link_libraries(01_core_record PRIVATE robot_mcap Threads::Threads)

# 读回只使用上游 mcap::McapReader，但 MCAP 实现编译在 robot_mcap 静态库里，
# 所以这里同时链接 robot_mcap 和 robot_mcap_upstream。
add_executable(02_read_session 02_read_session.cpp)
target_link_libraries(02_read_session PRIVATE robot_mcap robot_mcap_upstream)

add_executable(03_plugin_runtime 03_plugin_runtime.cpp)
target_link_libraries(03_plugin_runtime PRIVATE robot_mcap Threads::Threads)

# ROS 示例只在 plugins/ros2_jazzy 已经加入构建时存在。rclcpp 和 std_msgs 在这里
# 重新 find_package：子目录里的 find_package 变量不会传播到兄弟目录。
if(ROBOT_MCAP_WITH_ROS2)
  find_package(rclcpp REQUIRED)
  find_package(std_msgs REQUIRED)
  if(NOT TARGET std_msgs::std_msgs)
    add_library(std_msgs::std_msgs INTERFACE IMPORTED)
    set_target_properties(std_msgs::std_msgs PROPERTIES
      INTERFACE_LINK_LIBRARIES "${std_msgs_TARGETS}")
  endif()

  add_executable(04_ros2_record 04_ros2_record.cpp)
  target_link_libraries(04_ros2_record PRIVATE
    robot_mcap_ros2_adapter
    robot_mcap
    rclcpp::rclcpp
    std_msgs::std_msgs
    Threads::Threads)
  # 默认使用构建出的原生模块路径，命令行第二个参数可以覆盖。
  target_compile_definitions(04_ros2_record PRIVATE
    ROBOT_MCAP_ROS2_SOURCE_MODULE="$<TARGET_FILE:robot_mcap_ros2_source>")
  add_dependencies(04_ros2_record robot_mcap_ros2_source)
endif()
