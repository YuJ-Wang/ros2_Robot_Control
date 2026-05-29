cmake_minimum_required(VERSION 3.16)
project(fr5_kinematics)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(moveit_core REQUIRED)
find_package(moveit_ros_planning REQUIRED)

add_library(fr5_moveit_context_kinematics
  src/fr5_moveit_context.cpp
)

target_include_directories(fr5_moveit_context_kinematics PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)

target_link_libraries(fr5_moveit_context_kinematics
  Eigen3::Eigen
  moveit_core::moveit_robot_model
  moveit_core::moveit_robot_state
  moveit_ros_planning::moveit_robot_model_loader
  rclcpp::rclcpp
)

add_executable(fr5_pose_ik_node
  src/fr5_pose_ik_node.cpp
)

target_link_libraries(fr5_pose_ik_node PRIVATE
  fr5_moveit_context_kinematics
  Eigen3::Eigen
  ${geometry_msgs_TARGETS}
  rclcpp::rclcpp
  ${std_msgs_TARGETS}
)

install(TARGETS
  fr5_moveit_context_kinematics
  fr5_pose_ik_node
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY include/ DESTINATION include)

ament_package()
