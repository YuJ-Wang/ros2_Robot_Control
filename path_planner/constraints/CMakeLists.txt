cmake_minimum_required(VERSION 3.16)
project(fr5_constraints)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(CURL REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(moveit_core REQUIRED)
find_package(moveit_ros_planning REQUIRED)

add_executable(fr5_rcm_camera_to_target_node
  src/fr5_rcm_camera_to_target_node.cpp
)

target_include_directories(fr5_rcm_camera_to_target_node PRIVATE
  ${EIGEN3_INCLUDE_DIRS}
)

target_link_libraries(fr5_rcm_camera_to_target_node PRIVATE
  CURL::libcurl
  Eigen3::Eigen
  moveit_core::moveit_robot_model
  moveit_core::moveit_robot_state
  moveit_ros_planning::moveit_robot_model_loader
  ${geometry_msgs_TARGETS}
  rclcpp::rclcpp
  ${std_msgs_TARGETS}
)

install(TARGETS
  fr5_rcm_camera_to_target_node
  DESTINATION lib/${PROJECT_NAME}
)

install(PROGRAMS
  scripts/fr5_pixel_delta_to_camera_q_node.py
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
