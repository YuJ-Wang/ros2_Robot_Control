cmake_minimum_required(VERSION 3.16)
project(fr5_sim_controller)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)

add_library(fr5_joint_pid_controller
  src/joint_pid_controller.cpp
)

target_include_directories(fr5_joint_pid_controller PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)

target_link_libraries(fr5_joint_pid_controller Eigen3::Eigen)
ament_target_dependencies(fr5_joint_pid_controller rclcpp)

add_executable(fr5_joint_pid_demo src/demos/fr5_joint_pid_demo.cpp)
target_include_directories(fr5_joint_pid_demo PRIVATE include)
target_link_libraries(fr5_joint_pid_demo fr5_joint_pid_controller Eigen3::Eigen)
ament_target_dependencies(fr5_joint_pid_demo rclcpp)

add_executable(fr5_joint_pid_controller_node src/fr5_joint_pid_controller_node.cpp)
target_include_directories(fr5_joint_pid_controller_node PRIVATE include)
target_link_libraries(fr5_joint_pid_controller_node fr5_joint_pid_controller Eigen3::Eigen)
ament_target_dependencies(fr5_joint_pid_controller_node rclcpp std_msgs)

install(TARGETS
  fr5_joint_pid_controller
  fr5_joint_pid_demo
  fr5_joint_pid_controller_node
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY include/ DESTINATION include)

ament_package()
