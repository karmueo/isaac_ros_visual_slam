# 构建 RAW 离线双目惯性 SLAM 命令及其单元测试。
# SPDX-License-Identifier: Apache-2.0

cmake_minimum_required(VERSION 3.22.1)
project(isaac_slam_from_raw LANGUAGES CXX)

find_package(CUDAToolkit REQUIRED)
find_package(OpenCV REQUIRED COMPONENTS core imgcodecs)

set(USE_NVTX OFF)
set(CUVSLAM_BUILD_TARGET cuvslam)
include("${CMAKE_CURRENT_LIST_DIR}/../../cmake/cuvslam_external.cmake")

include("${CMAKE_CURRENT_LIST_DIR}/raw_data.cmake")

add_executable(isaac_slam_from_raw slam_from_raw.cpp)
target_include_directories(isaac_slam_from_raw SYSTEM PRIVATE ${OpenCV_INCLUDE_DIRS})
target_link_libraries(isaac_slam_from_raw PRIVATE isaac_raw_data cuvslam ${OpenCV_LIBS})
add_dependencies(isaac_slam_from_raw cuvslam_external)

if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  target_compile_options(isaac_raw_data PRIVATE -Wall -Wextra -Wpedantic)
  target_compile_options(isaac_slam_from_raw PRIVATE -Wall -Wextra -Wpedantic)
endif()

include(CTest)
if(BUILD_TESTING)
  find_package(GTest REQUIRED)
  add_executable(test_raw_slam test_raw_slam.cpp)
  target_link_libraries(test_raw_slam PRIVATE isaac_raw_data GTest::gtest_main)
  include(GoogleTest)
  gtest_discover_tests(test_raw_slam)
endif()
