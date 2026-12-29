cmake_minimum_required(VERSION 3.25)
project(openarm_srf VERSION 0.0.1 LANGUAGES CXX)

# srf_engine::srf_engine comes from the parent project, a srf-engine checkout (default: next to this repo),
# or — when neither is there — GitHub, fetched once on the first configure (SRF_ENGINE_GIT_TAG).
if(NOT TARGET srf_engine::srf_engine)
  set(SRF_ENGINE_DIR "${CMAKE_CURRENT_SOURCE_DIR}/../srf-engine" CACHE PATH "srf-engine checkout (fetched from GitHub when missing)")
  set(SRF_ENGINE_GIT_TAG "main" CACHE STRING "srf-engine branch or tag to fetch when there is no checkout")
  set(CMAKE_CXX_STANDARD 20)
  set(CMAKE_CXX_STANDARD_REQUIRED ON)
  set(CMAKE_CXX_EXTENSIONS OFF)
  set(SRF_BUILD_TESTS OFF)
  set(SRF_BUILD_BENCH OFF)
  if(EXISTS "${SRF_ENGINE_DIR}/CMakeLists.txt")
    add_subdirectory(${SRF_ENGINE_DIR} srf_engine_build)
  else()
    include(FetchContent)
    FetchContent_Declare(srf_engine GIT_REPOSITORY https://github.com/dooboostore-robotics/srf-engine.git GIT_TAG ${SRF_ENGINE_GIT_TAG} GIT_SHALLOW TRUE)
    FetchContent_MakeAvailable(srf_engine)
  endif()
endif()

# srf_control::srf_control (ros2_control-style hardware interface and its read/write loop): from the parent project, or a srf-control checkout next to this repo.
if(NOT TARGET srf_control::srf_control)
  set(SRF_CONTROL_DIR "${CMAKE_CURRENT_SOURCE_DIR}/../srf-control" CACHE PATH "srf-control checkout (fetched from GitHub when missing)")
  if(EXISTS "${SRF_CONTROL_DIR}/CMakeLists.txt")
    add_subdirectory(${SRF_CONTROL_DIR} srf_control_build)
  else()
    include(FetchContent)
    FetchContent_Declare(srf_control GIT_REPOSITORY https://github.com/dooboostore-robotics/srf-control.git GIT_TAG main GIT_SHALLOW TRUE)
    FetchContent_MakeAvailable(srf_control)
  endif()
endif()

option(OPENARM_SRF_BUILD_TESTS "Build openarm_srf tests" ${PROJECT_IS_TOP_LEVEL})

# The arms as a device (E-STOP, limits, speed), the ros2_control-style hardware interface and the node.
add_library(openarm_srf STATIC
  src/openarm_control.cpp
  src/openarm_base_hardware.cpp
  src/trajectory_check.cpp
  src/nodes/openarm_node.cpp)
add_library(openarm_srf::openarm_srf ALIAS openarm_srf)
target_include_directories(openarm_srf PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/include)
target_link_libraries(openarm_srf PUBLIC srf_engine::srf_engine srf_control::srf_control)

# The real arms (SocketCAN, Linux). From openarm_can of the maker (Apache-2.0) only the packing of the motor messages is used, so its CMake (CLI11, tools) stays out.
# Another checkout: -DFETCHCONTENT_SOURCE_DIR_OPENARM_CAN=<dir>
option(OPENARM_SRF_BUILD_HARDWARE "Build the real arms (CAN)" ON)
if(OPENARM_SRF_BUILD_HARDWARE AND CMAKE_SYSTEM_NAME STREQUAL "Linux")
  include(FetchContent)
  FetchContent_Declare(openarm_can GIT_REPOSITORY https://github.com/enactic/openarm_can.git GIT_TAG bfd4e52194aefe38389fa6e670be3738136facb9 SOURCE_SUBDIR no_cmake)  # 1.4.1
  FetchContent_MakeAvailable(openarm_can)
  add_library(openarm_srf_hardware STATIC
    src/openarm_hardware.cpp
    ${openarm_can_SOURCE_DIR}/src/openarm/damiao_motor/dm_motor.cpp
    ${openarm_can_SOURCE_DIR}/src/openarm/damiao_motor/dm_motor_control.cpp)
  add_library(openarm_srf::hardware ALIAS openarm_srf_hardware)
  target_include_directories(openarm_srf_hardware SYSTEM PRIVATE ${openarm_can_SOURCE_DIR}/include)
  target_link_libraries(openarm_srf_hardware PUBLIC openarm_srf)
endif()

if(OPENARM_SRF_BUILD_TESTS)
  get_target_property(SRF_ENGINE_SOURCE_DIR srf_engine SOURCE_DIR)  # the engine's test framework (srf-engine/tests)
  enable_testing()
  add_executable(openarm_srf_tests tests/test_openarm_base_hardware.cpp tests/test_trajectory_check.cpp ${SRF_ENGINE_SOURCE_DIR}/tests/test_main.cpp)
  target_include_directories(openarm_srf_tests PRIVATE ${SRF_ENGINE_SOURCE_DIR}/tests)
  target_link_libraries(openarm_srf_tests PRIVATE openarm_srf::openarm_srf)
  target_compile_options(openarm_srf_tests PRIVATE -Wall -Wextra -Wpedantic)
  if(TARGET openarm_srf_hardware)
    target_sources(openarm_srf_tests PRIVATE tests/test_openarm_hardware.cpp)
    target_link_libraries(openarm_srf_tests PRIVATE openarm_srf::hardware)
  endif()
  add_test(NAME openarm_srf_tests COMMAND openarm_srf_tests)
endif()

