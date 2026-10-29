cmake_minimum_required(VERSION 3.8)
project(event_detector_bag_recording_plugin)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(event_detector REQUIRED)
find_package(event_detector_bag_recording_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rosbag2_cpp REQUIRED)
find_package(rosbag2_storage_mcap REQUIRED)
set_target_properties(rosbag2_storage_mcap::rosbag2_storage_mcap PROPERTIES
    INTERFACE_INCLUDE_DIRECTORIES ""
  )
find_package(rosbag2_transport REQUIRED)
find_package(rosgraph_msgs REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(tf2_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2 REQUIRED)
find_package(vision_msgs REQUIRED)

set(TARGET_NAME event_detector_bag_recording_plugin)

add_library(${TARGET_NAME} SHARED
  src/rules/record_bag/RecordBagRule.cpp
)

pluginlib_export_plugin_description_file(event_detector plugins.xml)

target_include_directories(${TARGET_NAME} PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
target_compile_features(${TARGET_NAME} PUBLIC c_std_99 cxx_std_17)

ament_target_dependencies(${TARGET_NAME}
  event_detector
  event_detector_bag_recording_msgs
  geometry_msgs
  pluginlib
  rclcpp
  rosbag2_cpp
  rosbag2_storage_mcap
  rosbag2_storage
  rosbag2_transport
  rosgraph_msgs
  tf2_geometry_msgs
  tf2_msgs
  tf2_ros
  tf2
  vision_msgs
)

install(TARGETS ${TARGET_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

install(DIRECTORY launch
  DESTINATION share/${PROJECT_NAME}
  OPTIONAL
)

install(DIRECTORY config
  DESTINATION share/${PROJECT_NAME}
  OPTIONAL
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  set(ament_cmake_clang_format_CONFIG_FILE ${CMAKE_CURRENT_SOURCE_DIR}/../.vscode/format/.clang-format)
  set(ament_cmake_clang_tidy_CONFIG_FILE ${CMAKE_CURRENT_SOURCE_DIR}/../.vscode/lint/.clang-tidy)
  set(ament_cmake_flake8_CONFIG_FILE ${CMAKE_CURRENT_SOURCE_DIR}/../.vscode/lint/ament_flake8.ini)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
