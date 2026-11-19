// SPDX-FileCopyrightText: 2026 Isaac ROS Visual SLAM contributors
// Copyright (c) 2026 Isaac ROS Visual SLAM contributors
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
// http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.
//
// SPDX-License-Identifier: Apache-2.0

/**
 * @file trajectory.hpp
 * @brief 定义离线定位结果和 TUM 轨迹导出接口。
 */

#ifndef ISAAC_ROS_CUVSLAM__OFFLINE__TRAJECTORY_HPP_
#define ISAAC_ROS_CUVSLAM__OFFLINE__TRAJECTORY_HPP_

#include <Eigen/Geometry>

#include <cstdint>
#include <filesystem>
#include <string>
#include <vector>

namespace nvidia::isaac_ros::visual_slam::offline
{

/// 需要输出的传感器位姿。
enum class TrajectoryFrame
{
  Cam0,  ///< 左相机。
  Imu,  ///< IMU。
  Both,  ///< 同时输出左相机和 IMU。
};

/// 单帧左相机定位结果。
struct StampedPose
{
  int64_t time_ns;  ///< 原始相机时间，单位纳秒。
  Eigen::Isometry3d world_from_cam0;  ///< 左相机光学坐标系在 SLAM 地图中的位姿。
};

/**
 * @brief 将已排序的定位结果导出为首帧归零的 TUM 轨迹。
 * @param[in] directory 输出目录。
 * @param[in] stem 数据名、算法名和日期组成的文件名前缀。
 * @param[in] frame 要输出的传感器。
 * @param[in] poses 左相机在地图中的定位结果。
 * @param[in] cam0_from_imu IMU 到左相机的外参。
 * @return 已写出的文件路径。
 * @throws std::runtime_error 或 std::system_error 位姿为空、无效或文件写出失败。
 */
std::vector<std::filesystem::path> WriteTrajectories(
  const std::filesystem::path & directory, const std::string & stem, TrajectoryFrame frame,
  const std::vector<StampedPose> & poses, const Eigen::Isometry3d & cam0_from_imu);

}  // namespace nvidia::isaac_ros::visual_slam::offline

#endif  // ISAAC_ROS_CUVSLAM__OFFLINE__TRAJECTORY_HPP_
