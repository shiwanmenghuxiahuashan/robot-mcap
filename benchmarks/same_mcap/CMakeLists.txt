cmake_minimum_required(VERSION 3.22)
project(rosbag2_storage_mcap)
find_package(ament_cmake REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rcutils REQUIRED)
find_package(rosbag2_storage REQUIRED)
if(NOT DEFINED HUMBLE_MCAP_SOURCE OR NOT DEFINED MCAP_INCLUDE)
  message(FATAL_ERROR "Set HUMBLE_MCAP_SOURCE and MCAP_INCLUDE")
endif()
add_library(rosbag2_storage_mcap SHARED
  ${HUMBLE_MCAP_SOURCE}/src/mcap_storage.cpp
  ${HUMBLE_MCAP_SOURCE}/src/message_definition_cache.cpp
  vendor.cpp)
target_compile_features(rosbag2_storage_mcap PRIVATE cxx_std_17)
target_include_directories(rosbag2_storage_mcap BEFORE PRIVATE ${MCAP_INCLUDE} ${HUMBLE_MCAP_SOURCE}/include)
target_compile_definitions(rosbag2_storage_mcap PRIVATE
  MCAP_COMPRESSION_NO_LZ4 MCAP_COMPRESSION_NO_ZSTD
  ROSBAG2_STORAGE_MCAP_BUILDING_DLL ROSBAG2_STORAGE_MCAP_BUILDING_LIBRARY
  ROSBAG2_STORAGE_MCAP_HAS_STORAGE_OPTIONS ROSBAG2_STORAGE_MCAP_WRITER_CREATES_DIRECTORY
  ROSBAG2_STORAGE_MCAP_OVERRIDE_SEEK_METHOD ROSBAG2_STORAGE_MCAP_HAS_YAML_HPP)
ament_target_dependencies(rosbag2_storage_mcap pluginlib rcutils rosbag2_storage ament_index_cpp)
# Keep MCAP internals local to the plugin: avoid symbol interposition with the host's MCAP.
target_compile_options(rosbag2_storage_mcap PRIVATE -fvisibility=hidden)
target_link_options(rosbag2_storage_mcap PRIVATE -Wl,-Bsymbolic)

pluginlib_export_plugin_description_file(rosbag2_storage plugin_description.xml)
install(TARGETS rosbag2_storage_mcap LIBRARY DESTINATION lib)
ament_package()
