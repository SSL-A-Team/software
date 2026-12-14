cmake_minimum_required(VERSION 3.5)
project(ateam_vision_filter)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(ateam_geometry REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(ateam_common REQUIRED)
find_package(ateam_msgs REQUIRED)
find_package(ssl_league_msgs REQUIRED)
find_package(eigen3_cmake_module REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(Boost REQUIRED)
find_package(angles REQUIRED)

add_library(${PROJECT_NAME} SHARED
  src/ateam_vision_filter_node.cpp
  src/message_conversions.cpp
  src/publisher.cpp
  src/tracker.cpp
)
target_include_directories(${PROJECT_NAME} PRIVATE src)
set_target_properties(${PROJECT_NAME} PROPERTIES CXX_STANDARD 23)
ament_target_dependencies(${PROJECT_NAME}
  rclcpp
  rclcpp_components
  ateam_common
  ateam_geometry
  ateam_msgs
  ssl_league_msgs
  Eigen3
  tf2
  tf2_geometry_msgs
  angles
)
rclcpp_components_register_node(
  ${PROJECT_NAME}
  PLUGIN "ateam_vision_filter::VisionFilterNode"
  EXECUTABLE ateam_vision_filter_node
)
install(TARGETS ${PROJECT_NAME} DESTINATION lib)

install(DIRECTORY
  scripts/
  DESTINATION lib/${PROJECT_NAME}
  USE_SOURCE_PERMISSIONS
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()
  # add_subdirectory(test)
endif()

ament_package()
