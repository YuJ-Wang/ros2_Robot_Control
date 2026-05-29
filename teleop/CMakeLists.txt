cmake_minimum_required(VERSION 3.16)
project(fr5_teleop)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(moveit_core REQUIRED)
find_package(moveit_ros_planning REQUIRED)

add_library(fr5_moveit_context_teleop
  src/fr5_moveit_context.cpp
)

target_include_directories(fr5_moveit_context_teleop PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)

target_link_libraries(fr5_moveit_context_teleop
  Eigen3::Eigen
  moveit_core::moveit_robot_model
  moveit_core::moveit_robot_state
  moveit_ros_planning::moveit_robot_model_loader
  rclcpp::rclcpp
)

add_executable(fr5_keyboard_desired_q_node
  src/fr5_keyboard_desired_q_node.cpp
)

target_include_directories(fr5_keyboard_desired_q_node PRIVATE include)
target_link_libraries(fr5_keyboard_desired_q_node
  fr5_moveit_context_teleop
  Eigen3::Eigen
  rclcpp::rclcpp
  ${geometry_msgs_TARGETS}
  ${std_msgs_TARGETS}
)

add_executable(fr5_keyboard_desired_q_node_rcm
  src/fr5_keyboard_desired_q_node_rcm.cpp
)

target_include_directories(fr5_keyboard_desired_q_node_rcm PRIVATE include)
target_link_libraries(fr5_keyboard_desired_q_node_rcm
  fr5_moveit_context_teleop
  Eigen3::Eigen
  rclcpp::rclcpp
  ${geometry_msgs_TARGETS}
  ${std_msgs_TARGETS}
)

add_executable(keyboard_control_statemachine
  src/keyboard_control_statemachine.cpp
)

target_link_libraries(keyboard_control_statemachine
  rclcpp::rclcpp
  ${std_msgs_TARGETS}
)

install(TARGETS
  fr5_moveit_context_teleop
  fr5_keyboard_desired_q_node
  fr5_keyboard_desired_q_node_rcm
  keyboard_control_statemachine
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY include/ DESTINATION include)

ament_package()
