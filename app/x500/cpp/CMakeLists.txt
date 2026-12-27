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

# NMPC 2027 (plan Task 4): the SQP backend (acados), off by default so every existing build is unchanged. Needs the
# generated solvers and nmpc27_gen.hpp (app/x500/nmpc27/ocp_px4cl.py --export-node) and acados (env.sh: ACADOS_SOURCE_DIR).
option(X500_SQP "Build the NMPC 2027 SQP backend (acados)" OFF)
if(X500_SQP)
  enable_language(C)
  set(ACADOS_SOURCE_DIR "$ENV{ACADOS_SOURCE_DIR}" CACHE PATH "acados (include/, lib/)")
  set(NMPC27_GEN_DIR "${CMAKE_CURRENT_SOURCE_DIR}/../nmpc27/c_generated" CACHE PATH "generated solvers + nmpc27_gen.hpp")
  # optimisation flags of the SQP targets (generated C, backend, replay); default -O2 keeps every existing build unchanged.
  # The KV260 build (plan Task 7, nmpc27_board.sh) passes "-O3;-mcpu=cortex-a53" (a CMake list).
  set(X500_SQP_OPT "-O2" CACHE STRING "optimisation flags of the SQP targets")
  if(NOT EXISTS "${ACADOS_SOURCE_DIR}/include/acados_c/ocp_nlp_interface.h")
    message(FATAL_ERROR "X500_SQP: acados not found at ACADOS_SOURCE_DIR='${ACADOS_SOURCE_DIR}'")
  endif()
  set(X500_SQP_SOLVERS px4cl_A_rti px4cl_B_rti px4cl_B_conv)
  set(X500_SQP_GEN_SRC "")
  set(X500_SQP_GEN_INC "")
  foreach(S ${X500_SQP_SOLVERS})
    if(NOT EXISTS "${NMPC27_GEN_DIR}/${S}/acados_solver_${S}.c")
      message(FATAL_ERROR "X500_SQP: ${NMPC27_GEN_DIR}/${S} missing: run ocp_px4cl.py --export-node")
    endif()
    file(GLOB _src "${NMPC27_GEN_DIR}/${S}/acados_solver_${S}.c" "${NMPC27_GEN_DIR}/${S}/${S}_model/*.c"
         "${NMPC27_GEN_DIR}/${S}/${S}_constraints/*.c")
    list(APPEND X500_SQP_GEN_SRC ${_src})
    list(APPEND X500_SQP_GEN_INC "${NMPC27_GEN_DIR}/${S}")
  endforeach()
  # the generated C as acados' own Makefile compiles it (-std=c99 -O2 -fPIC)
  add_library(x500_sqp_gen STATIC ${X500_SQP_GEN_SRC})
  set_target_properties(x500_sqp_gen PROPERTIES C_STANDARD 99 POSITION_INDEPENDENT_CODE ON)
  target_compile_options(x500_sqp_gen PRIVATE ${X500_SQP_OPT})
  target_include_directories(x500_sqp_gen PUBLIC ${X500_SQP_GEN_INC} "${NMPC27_GEN_DIR}" "${ACADOS_SOURCE_DIR}/include"
                             "${ACADOS_SOURCE_DIR}/include/acados" "${ACADOS_SOURCE_DIR}/include/blasfeo/include"
                             "${ACADOS_SOURCE_DIR}/include/hpipm/include")
  target_link_directories(x500_sqp_gen PUBLIC "${ACADOS_SOURCE_DIR}/lib")
  target_link_libraries(x500_sqp_gen PUBLIC acados hpipm blasfeo m)
  add_library(x500_sqp STATIC src/core/sqp_backend.cpp)
  target_include_directories(x500_sqp PUBLIC $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>)
  target_compile_options(x500_sqp PRIVATE ${X500_SQP_OPT} -Wall -Wextra)
  target_link_libraries(x500_sqp PUBLIC x500_sqp_gen)
  set_target_properties(x500_sqp PROPERTIES POSITION_INDEPENDENT_CODE ON)
  add_executable(x500_sqp_replay src/harness/sqp_replay_main.cpp)
  target_compile_options(x500_sqp_replay PRIVATE ${X500_SQP_OPT} -Wall)
  target_link_libraries(x500_sqp_replay x500_sqp)
  set_target_properties(x500_sqp_replay PROPERTIES BUILD_RPATH "${ACADOS_SOURCE_DIR}/lib" INSTALL_RPATH "${ACADOS_SOURCE_DIR}/lib")
endif()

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
  if(X500_SQP)  # NMPC 2027: --mode sqp
    target_compile_definitions(x500_node PRIVATE X500_SQP=1)
    target_link_libraries(x500_node x500_sqp)
    # $ORIGIN first: the container build ships libacados/libhpipm/libblasfeo next to the binary (build_node_jazzy.sh)
    set_target_properties(x500_node PROPERTIES BUILD_RPATH "\$ORIGIN;${ACADOS_SOURCE_DIR}/lib"
                                               INSTALL_RPATH "\$ORIGIN;${ACADOS_SOURCE_DIR}/lib")
    # DT_RPATH (not RUNPATH): it also applies to libacados' own dependencies (libhpipm, libblasfeo)
    target_link_options(x500_node PRIVATE -Wl,--disable-new-dtags)
  endif()
  if(COMMAND ament_target_dependencies)
    ament_target_dependencies(x500_node rclcpp px4_msgs geometry_msgs nav_msgs)
  endif()
  install(TARGETS x500_node x500_replay x500_core_tests x500_link_test DESTINATION lib/${PROJECT_NAME})
  ament_package()
else()
  message(STATUS "x500_cpp_node: ROS 2 (ament_cmake, rclcpp, px4_msgs) not found: core, harness and tests only")
endif()
