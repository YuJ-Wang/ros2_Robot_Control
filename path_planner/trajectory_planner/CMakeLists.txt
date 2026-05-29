cmake_minimum_required(VERSION 3.16)
project(fr5_trajectory_planner)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)

add_executable(fr5_quintic_trajectory_node
  src/fr5_quintic_trajectory_node.cpp
)

target_link_libraries(fr5_quintic_trajectory_node PRIVATE
  rclcpp::rclcpp
  ${std_msgs_TARGETS}
)

install(TARGETS
  fr5_quintic_trajectory_node
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
