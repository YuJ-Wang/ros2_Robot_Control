cmake_minimum_required(VERSION 3.16)
project(fr5_sdk_execution)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)

set(FAIRINO_SDK_ROOT
  "${CMAKE_CURRENT_SOURCE_DIR}/../../frcobot_ros2/fairino_hardware_v3_9_5"
  CACHE PATH "Path to the official Fairino SDK wrapper package root")

set(FAIRINO_SDK_INCLUDE_DIR "${FAIRINO_SDK_ROOT}/libfairino/include")
set(FAIRINO_SDK_LIBRARY "${FAIRINO_SDK_ROOT}/libfairino/lib/libfairino.so.2.3.5")

if(NOT EXISTS "${FAIRINO_SDK_INCLUDE_DIR}/robot.h")
  message(FATAL_ERROR "Could not find robot.h under ${FAIRINO_SDK_INCLUDE_DIR}")
endif()

if(NOT EXISTS "${FAIRINO_SDK_LIBRARY}")
  message(FATAL_ERROR "Could not find libfairino at ${FAIRINO_SDK_LIBRARY}")
endif()

add_executable(fr5_servoj_executor_node
  src/fr5_servoj_executor_node.cpp
)

target_include_directories(fr5_servoj_executor_node PRIVATE
  "${FAIRINO_SDK_INCLUDE_DIR}"
)

target_link_libraries(fr5_servoj_executor_node PRIVATE
  rclcpp::rclcpp
  ${std_msgs_TARGETS}
  "${FAIRINO_SDK_LIBRARY}"
)

set_target_properties(fr5_servoj_executor_node PROPERTIES
  BUILD_RPATH "${FAIRINO_SDK_ROOT}/libfairino/lib"
  INSTALL_RPATH "${FAIRINO_SDK_ROOT}/libfairino/lib"
)

install(TARGETS
  fr5_servoj_executor_node
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
