cmake_minimum_required(VERSION 3.8)
project(target_follower_control)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(target_follower_msgs REQUIRED)

include_directories(
  include
)

# Executable Node
add_executable(follower_controller_node
  src/follower_controller.cpp
  src/pid_controller.cpp
)

ament_target_dependencies(follower_controller_node
  rclcpp
  geometry_msgs
  sensor_msgs
  target_follower_msgs
)

# Install executable and configs
install(TARGETS
  follower_controller_node
  DESTINATION lib/${PROJECT_NAME}
)

install(
  DIRECTORY include/
  DESTINATION include
)

install(
  DIRECTORY config launch
  DESTINATION share/${PROJECT_NAME}
)

ament_export_include_directories(include)
ament_package()
