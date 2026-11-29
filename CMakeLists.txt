cmake_minimum_required(VERSION 3.22)
project(robot_mcap LANGUAGES CXX)

include(CTest)
include(cmake/Dependencies.cmake)

find_package(Threads REQUIRED)

# 源码按业务模块分组。common、io、mcap 是技术支撑模块，其余目录按业务能力命名。
# 私有头通过 PRIVATE src 根目录包含。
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
target_compile_features(robot_mcap PUBLIC cxx_std_17)
target_include_directories(robot_mcap PUBLIC include PRIVATE src)
set_target_properties(robot_mcap PROPERTIES POSITION_INDEPENDENT_CODE ON)
target_link_libraries(robot_mcap PRIVATE
  robot_mcap_upstream Threads::Threads ${CMAKE_DL_LIBS})

if(BUILD_TESTING)
  add_executable(mcap_roundtrip_test tests/mcap_roundtrip_test.cpp)
  target_link_libraries(mcap_roundtrip_test PRIVATE robot_mcap robot_mcap_upstream)
  add_test(NAME mcap_roundtrip COMMAND mcap_roundtrip_test "${CMAKE_CURRENT_BINARY_DIR}")
  set_tests_properties(mcap_roundtrip PROPERTIES TIMEOUT 60)

  add_executable(recorder_lifecycle_test tests/recorder_lifecycle_test.cpp)
  target_link_libraries(recorder_lifecycle_test
    PRIVATE robot_mcap robot_mcap_upstream Threads::Threads)
  target_include_directories(recorder_lifecycle_test PRIVATE tests)
  add_test(NAME recorder_lifecycle
    COMMAND recorder_lifecycle_test "${CMAKE_CURRENT_BINARY_DIR}"
            "${CMAKE_CURRENT_SOURCE_DIR}/tests/fixtures/session-v1")
  set_tests_properties(recorder_lifecycle PROPERTIES TIMEOUT 120)

  add_library(robot_mcap_test_plugin SHARED tests/plugin_test_module.cpp)
  target_link_libraries(robot_mcap_test_plugin PRIVATE robot_mcap)
  target_include_directories(robot_mcap_test_plugin PRIVATE tests)

  add_library(robot_mcap_test_bad_plugin SHARED tests/plugin_test_bad_module.cpp)
  target_link_libraries(robot_mcap_test_bad_plugin PRIVATE robot_mcap)
  target_include_directories(robot_mcap_test_bad_plugin PRIVATE tests)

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

  add_executable(record_replay_test tests/record_replay_test.cpp)
  target_link_libraries(record_replay_test
    PRIVATE robot_mcap robot_mcap_upstream Threads::Threads)
  target_include_directories(record_replay_test PRIVATE tests)
  add_test(NAME record_replay COMMAND record_replay_test "${CMAKE_CURRENT_BINARY_DIR}")
  set_tests_properties(record_replay PROPERTIES TIMEOUT 120)
endif()

option(ROBOT_MCAP_BUILD_BENCHMARKS "Build benchmark executables" OFF)

option(ROBOT_MCAP_WITH_ROS2 "Build the ROS 2 Jazzy adapter and tests" OFF)
if(ROBOT_MCAP_WITH_ROS2)
  add_subdirectory(plugins/ros2_jazzy)
endif()

if(ROBOT_MCAP_BUILD_BENCHMARKS)
  add_executable(robot_mcap_core_bench benchmarks/core_bench.cpp)
  target_link_libraries(robot_mcap_core_bench
    PRIVATE robot_mcap robot_mcap_upstream Threads::Threads)
  target_include_directories(robot_mcap_core_bench PRIVATE tests)
  target_compile_definitions(robot_mcap_core_bench
    PRIVATE ROBOT_MCAP_BENCH_BUILD_TYPE="$<CONFIG>")
endif()
