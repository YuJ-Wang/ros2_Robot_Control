cmake_minimum_required(VERSION 3.16)
project(fr5_simulation_cpp LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(OpenGL REQUIRED)
find_package(glfw3 REQUIRED)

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

add_executable(run_fr5_sim_cpp
  src/run_fr5_sim.cpp
)

target_include_directories(run_fr5_sim_cpp PRIVATE "${MUJOCO_INCLUDE_DIR}")
target_link_libraries(run_fr5_sim_cpp PRIVATE "${MUJOCO_LIBRARY}" glfw OpenGL::GL)
