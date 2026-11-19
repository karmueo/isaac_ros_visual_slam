# SPDX-FileCopyrightText: 2026 Isaac ROS Visual SLAM contributors
# Copyright (c) 2026 Isaac ROS Visual SLAM contributors
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
# http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.
#
# SPDX-License-Identifier: Apache-2.0

# 定义离线回放程序和 ROS 包测试共用的数据与轨迹库。

find_package(Eigen3 REQUIRED NO_MODULE)
find_package(yaml-cpp REQUIRED)

add_library(isaac_raw_data STATIC
  ${CMAKE_CURRENT_LIST_DIR}/raw_data.cpp
  ${CMAKE_CURRENT_LIST_DIR}/trajectory.cpp
)
target_compile_features(isaac_raw_data PUBLIC cxx_std_17)
target_include_directories(isaac_raw_data PUBLIC "${CMAKE_CURRENT_LIST_DIR}")
target_link_libraries(isaac_raw_data PUBLIC Eigen3::Eigen PRIVATE yaml-cpp::yaml-cpp)
