cmake_minimum_required(VERSION 3.16)
project(fr5_simulation_bridge)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(OpenGL REQUIRED)
find_package(glfw3 REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)

# You can point MUJOCO_ROOT to a MuJoCo Python package directory, for example:
#   export MUJOCO_ROOT=$HOME/anaconda3/envs/i2dl/lib/python3.11/site-packages/mujoco
set(MUJOCO_ROOT "$ENV{MUJOCO_ROOT}" CACHE PATH "Path to the MuJoCo root directory")

if(NOT MUJOCO_ROOT)
  message(FATAL_ERROR "MUJOCO_ROOT is not set. Please export MUJOCO_ROOT to your MuJoCo installation root.")
endif()

find_path(MUJOCO_INCLUDE_DIR
  NAMES mujoco/mujoco.h
  PATHS "${MUJOCO_ROOT}/include"
  NO_DEFAULT_PATH
)

find_library(MUJOCO_LIBRARY
  NAMES mujoco libmujoco.so libmujoco.so.3.8.0 libmujoco.so.2.3.7
  PATHS "${MUJOCO_ROOT}" "${MUJOCO_ROOT}/lib"
  NO_DEFAULT_PATH
)

if(NOT MUJOCO_INCLUDE_DIR)
  message(FATAL_ERROR "Could not find mujoco/mujoco.h under ${MUJOCO_ROOT}/include")
endif()

if(NOT MUJOCO_LIBRARY)
  message(FATAL_ERROR "Could not find libmujoco under ${MUJOCO_ROOT} or ${MUJOCO_ROOT}/lib")
endif()

add_executable(fr5_mujoco_torque_bridge_node
  src/fr5_mujoco_torque_bridge_node.cpp
)

target_include_directories(fr5_mujoco_torque_bridge_node PRIVATE "${MUJOCO_INCLUDE_DIR}")
target_link_libraries(fr5_mujoco_torque_bridge_node PRIVATE
  "${MUJOCO_LIBRARY}"
  rclcpp::rclcpp
  ${std_msgs_TARGETS}
)

add_executable(fr5_mujoco_position_bridge_node
  src/fr5_mujoco_position_bridge_node.cpp
)

target_include_directories(fr5_mujoco_position_bridge_node PRIVATE "${MUJOCO_INCLUDE_DIR}")
target_link_libraries(fr5_mujoco_position_bridge_node PRIVATE
  "${MUJOCO_LIBRARY}"
  rclcpp::rclcpp
  ${std_msgs_TARGETS}
)

add_executable(fr5_mujoco_position_viewer_bridge_node
  src/fr5_mujoco_position_viewer_bridge_node.cpp
)

target_include_directories(fr5_mujoco_position_viewer_bridge_node PRIVATE "${MUJOCO_INCLUDE_DIR}")
target_include_directories(fr5_mujoco_position_viewer_bridge_node PRIVATE ${EIGEN3_INCLUDE_DIRS})
target_link_libraries(fr5_mujoco_position_viewer_bridge_node PRIVATE
  "${MUJOCO_LIBRARY}"
  glfw
  OpenGL::GL
  Eigen3::Eigen
  ${geometry_msgs_TARGETS}
  rclcpp::rclcpp
  ${sensor_msgs_TARGETS}
  ${std_msgs_TARGETS}
)

install(TARGETS
  fr5_mujoco_torque_bridge_node
  fr5_mujoco_position_bridge_node
  fr5_mujoco_position_viewer_bridge_node
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY launch
  DESTINATION share/${PROJECT_NAME}
)

install(PROGRAMS
  scripts/fr5_pi0_inference_node.py
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
