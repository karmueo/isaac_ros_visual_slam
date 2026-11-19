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
 * @file trajectory.cpp
 * @brief 换算传感器位姿并通过临时文件发布 TUM 轨迹。
 */

#include "trajectory.hpp"

#include <unistd.h>

#include <cerrno>
#include <cstdlib>
#include <fstream>
#include <iomanip>
#include <locale>
#include <optional>
#include <stdexcept>
#include <system_error>

#include "raw_data.hpp"

namespace nvidia::isaac_ros::visual_slam::offline
{
namespace fs = std::filesystem;
namespace
{

/// 管理本次运行的临时文件，在输出失败时回收已发布的本次结果。
class PendingTrajectory
{
public:
  /** @brief 在目标目录创建专用临时文件。 */
  explicit PendingTrajectory(const fs::path & target)
  : target_(target)
  {
    std::string pattern = target.string() + ".partial.XXXXXX";  // mkstemp 路径模板。
    const int fd = ::mkstemp(pattern.data());  // 独占创建的临时文件描述符。
    if (fd < 0) {
      throw std::system_error(errno, std::generic_category(), "Create " + target.string());
    }
    ::close(fd);
    temp_ = pattern;
  }

  /** @brief 清理临时文件以及未提交的输出。 */
  ~PendingTrajectory()
  {
    std::error_code ignored;  // 析构期间尽力清理。
    if (rollback_) {
      fs::remove(target_, ignored);
    }
    fs::remove(temp_, ignored);
  }

  PendingTrajectory(const PendingTrajectory &) = delete;  ///< 文件只由创建者管理。
  PendingTrajectory & operator=(const PendingTrajectory &) = delete;  ///< 禁止转移清理责任。

  /** @brief 以纳秒精度写出首帧归零的传感器位姿。 */
  void Write(const std::vector<StampedPose> & poses, const Eigen::Isometry3d & cam0_from_sensor)
  {
    std::ofstream stream(temp_);  // 临时轨迹文件。
    stream.exceptions(std::ios::failbit | std::ios::badbit);
    stream.imbue(std::locale::classic());
    stream << std::setprecision(17);
    const Eigen::Isometry3d start_from_world =
      (poses.front().world_from_cam0 * cam0_from_sensor).inverse();  // 地图到首帧传感器。
    int64_t previous_ns = -1;  // 已输出的最近时间。
    for (const auto & pose : poses) {
      if (pose.time_ns <= previous_ns || !pose.world_from_cam0.matrix().allFinite()) {
        throw std::runtime_error("Invalid SLAM pose at " + std::to_string(pose.time_ns) + " ns");
      }
      // 第一条直接写单位位姿，避免浮点计算在零附近产生残差。
      Eigen::Isometry3d relative = Eigen::Isometry3d::Identity();  // 传感器相对首帧位姿。
      if (previous_ns >= 0) {
        relative = start_from_world * pose.world_from_cam0 * cam0_from_sensor;
      }
      const auto translation = relative.translation();  // 平移，单位米。
      const auto rotation = Eigen::Quaterniond(relative.linear()).normalized();  // x y z w。
      stream << pose.time_ns / kNanosecondsPerSecond << '.'
             << std::setfill('0') << std::setw(9) << pose.time_ns % kNanosecondsPerSecond
             << std::setfill(' ') << ' '
             << translation.x() << ' ' << translation.y() << ' ' << translation.z() << ' '
             << rotation.x() << ' ' << rotation.y() << ' ' << rotation.z() << ' '
             << rotation.w() << '\n';
      previous_ns = pose.time_ns;
    }
    stream.close();
  }

  /** @brief 原子创建最终文件名，遇到重名时保留原有文件。 */
  void Publish()
  {
    fs::create_hard_link(temp_, target_);
    rollback_ = true;
  }

  /** @brief 保留已经发布的轨迹文件。 */
  void Keep() noexcept
  {
    rollback_ = false;
  }

private:
  fs::path target_;  ///< 最终输出文件名。
  fs::path temp_;  ///< 同目录下的临时文件。
  bool rollback_ = false;  ///< 本次已发布的文件是否仍需在失败时回收。
};

}  // namespace

/** @brief 写完所选轨迹，再发布最终文件名。 */
std::vector<fs::path> WriteTrajectories(
  const fs::path & directory, const std::string & stem, TrajectoryFrame frame,
  const std::vector<StampedPose> & poses, const Eigen::Isometry3d & cam0_from_imu)
{
  if (poses.empty()) {
    throw std::runtime_error("No valid SLAM poses to export");
  }
  fs::create_directories(directory);
  std::vector<fs::path> paths{directory / (stem + "_trajectory.txt")};  // 最终输出路径。
  PendingTrajectory primary(paths.front());  // 单模式轨迹或双模式的左相机轨迹。
  const Eigen::Isometry3d primary_extrinsic =
    frame == TrajectoryFrame::Imu ? cam0_from_imu : Eigen::Isometry3d::Identity();  // 主轨迹外参。
  primary.Write(poses, primary_extrinsic);

  std::optional<PendingTrajectory> secondary;  // 双模式的 IMU 轨迹。
  if (frame == TrajectoryFrame::Both) {
    paths.push_back(directory / (stem + "_imu_trajectory.txt"));
    secondary.emplace(paths.back());
    secondary->Write(poses, cam0_from_imu);
  }

  primary.Publish();
  if (secondary) {
    secondary->Publish();
    secondary->Keep();
  }
  primary.Keep();
  return paths;
}

}  // namespace nvidia::isaac_ros::visual_slam::offline
