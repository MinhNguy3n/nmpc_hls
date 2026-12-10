cmake_minimum_required(VERSION 3.16)
project(x500_cpp_node CXX)

# The X500 vehicle node in C++ (docs/x500/cpp_node_plan.md). The core library, the replay harness and the unit tests
# build with plain CMake (no ROS); the rclcpp node builds when ament_cmake, rclcpp and px4_msgs are found
# (Jazzy on the PC's container, Humble on the board).
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
# Identity with the Python node: one IEEE operation at a time, no fused multiply-add, no fast-math, and no merging of
# cos(a) and sin(a) into one sincos() call (Python calls libm's cos and sin; glibc's sincos can differ from cos by
# 1 ulp: found on the slice, xref) (section 2.6)
set(X500_FP_FLAGS -O2 -ffp-contract=off -fno-fast-math -fno-unsafe-math-optimizations
    -fno-builtin-sin -fno-builtin-cos -fno-builtin-sincos)
# np.linalg.norm's rounding follows the machine's OpenBLAS ddot (pyarith.hpp np_norm3): AUTO = fused on aarch64
set(X500_NORM_FMA AUTO CACHE STRING "AUTO, ON or OFF: np.linalg.norm as a fused chain (aarch64 OpenBLAS)")
if(NOT X500_NORM_FMA STREQUAL "AUTO")
  if(X500_NORM_FMA)
    add_compile_definitions(X500_NORM_FMA=1)
  else()
    add_compile_definitions(X500_NORM_FMA=0)
  endif()
endif()
set(X500_POINTS_DIR "${CMAKE_CURRENT_SOURCE_DIR}/../params/px4cl_points" CACHE PATH "PX4CL model point files")

add_library(x500_core STATIC
  src/core/pyarith.cpp src/core/model.cpp src/core/vehicle.cpp src/core/plan.cpp src/core/logbuf.cpp
  src/core/node_core.cpp)
target_include_directories(x500_core PUBLIC $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>)
target_compile_options(x500_core PRIVATE ${X500_FP_FLAGS} -Wall -Wextra)
set_target_properties(x500_core PROPERTIES POSITION_INDEPENDENT_CODE ON)
find_package(Threads REQUIRED)
target_link_libraries(x500_core PUBLIC Threads::Threads)

add_executable(x500_replay src/harness/replay_main.cpp)
target_compile_options(x500_replay PRIVATE ${X500_FP_FLAGS} -Wall)
target_compile_definitions(x500_replay PRIVATE X500_POINTS_DIR="${X500_POINTS_DIR}")
target_link_libraries(x500_replay x500_core)

add_executable(x500_core_tests tests/core_tests.cpp)
target_compile_options(x500_core_tests PRIVATE ${X500_FP_FLAGS} -Wall)
target_compile_definitions(x500_core_tests PRIVATE X500_POINTS_DIR="${X500_POINTS_DIR}")
target_link_libraries(x500_core_tests x500_core)

add_executable(x500_link_test tests/link_tests.cpp)
target_compile_options(x500_link_test PRIVATE ${X500_FP_FLAGS} -Wall)
target_link_libraries(x500_link_test x500_core)

find_package(ament_cmake QUIET)
find_package(rclcpp QUIET)
find_package(px4_msgs QUIET)
find_package(geometry_msgs QUIET)
find_package(nav_msgs QUIET)
if(ament_cmake_FOUND AND rclcpp_FOUND AND px4_msgs_FOUND AND geometry_msgs_FOUND AND nav_msgs_FOUND)
  add_executable(x500_node src/ros/node_main.cpp)
  target_compile_options(x500_node PRIVATE ${X500_FP_FLAGS} -Wall)
  target_compile_definitions(x500_node PRIVATE X500_POINTS_DIR="${X500_POINTS_DIR}")
  target_link_libraries(x500_node x500_core)
  if(COMMAND ament_target_dependencies)
    ament_target_dependencies(x500_node rclcpp px4_msgs geometry_msgs nav_msgs)
  endif()
  install(TARGETS x500_node x500_replay x500_core_tests x500_link_test DESTINATION lib/${PROJECT_NAME})
  ament_package()
else()
  message(STATUS "x500_cpp_node: ROS 2 (ament_cmake, rclcpp, px4_msgs) not found: core, harness and tests only")
endif()
