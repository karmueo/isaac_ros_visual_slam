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
 * @file raw_data.hpp
 * @brief 定义 EGO RAW 数据、标定和离线回放顺序。
 */

#ifndef ISAAC_ROS_CUVSLAM__OFFLINE__RAW_DATA_HPP_
#define ISAAC_ROS_CUVSLAM__OFFLINE__RAW_DATA_HPP_

#include <Eigen/Geometry>

#include <array>
#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <vector>

namespace nvidia::isaac_ros::visual_slam::offline
{

/// 图像和 IMU 纳秒时间戳的换算因子。
inline constexpr int64_t kNanosecondsPerSecond = 1'000'000'000;

/// 对齐表中的一张左右拼接图。
struct RawImage
{
  int64_t time_ns;  ///< 相机时间戳。
  std::filesystem::path path;  ///< 图像路径。
};

/// 离线回放的一条 IMU 测量，使用 SI 单位。
struct RawImu
{
  int64_t time_ns;  ///< 对齐表中的 IMU 时间戳。
  Eigen::Vector3d gyro;  ///< 角速度，单位 rad/s。
  Eigen::Vector3d accel;  ///< 加速度，单位 m/s²。
};

/// RAW 图像索引和 IMU 测量。
struct RawDataset
{
  std::vector<RawImage> images;  ///< 按相机时间排序的图像索引。
  std::vector<RawImu> imu;  ///< 按 IMU 时间排序的测量。
};

/// 单目鱼眼内参和 IMU 到相机的刚体外参。
struct CameraCalibration
{
  int width;  ///< 单目图像宽度，单位像素。
  int height;  ///< 单目图像高度，单位像素。
  std::array<double, 4> intrinsics;  ///< 焦距和主点，顺序为 fx、fy、cx、cy。
  std::array<double, 4> distortion;  ///< 鱼眼畸变系数 k1 至 k4。
  Eigen::Isometry3d camera_from_imu;  ///< IMU 到相机光学坐标系的变换，平移单位米。
};

/// EGO 双目与 IMU 标定参数，使用 SI 单位。
struct Calibration
{
  std::array<CameraCalibration, 2> cameras;  ///< 左、右相机的标定。
  Eigen::Vector3d gyro_bias;  ///< 陀螺仪偏置，单位 rad/s。
  Eigen::Vector3d accel_bias;  ///< 加速度计偏置，单位 m/s²。
  Eigen::Matrix3d gyro_correction;  ///< 陀螺比例、非正交和轴向校正矩阵。
  Eigen::Matrix3d accel_correction;  ///< 加速度计比例和非正交校正矩阵。
  double gyro_noise;  ///< 陀螺仪噪声密度。
  double gyro_walk;  ///< 陀螺仪随机游走。
  double accel_noise;  ///< 加速度计噪声密度。
  double accel_walk;  ///< 加速度计随机游走。
  double imu_offset_sec;  ///< 将 IMU 时间换到相机时间轴的修正量，单位秒。
};

/// 每次跟踪前需要送入的新 IMU 测量范围。
struct ReplayFrame
{
  std::size_t image_index;  ///< 当前图像在 RAW 数据中的索引。
  std::size_t imu_end;  ///< 本帧可用 IMU 测量的尾后索引。
};

/// 可回放的图像和按原因统计的跳帧数。
struct ReplaySchedule
{
  std::vector<ReplayFrame> frames;  ///< 按相机时间排序的回放帧。
  int64_t imu_offset_ns;  ///< IMU 时间修正量，单位纳秒。
  std::size_t early = 0;  ///< 早于首条 IMU 的图像数。
  std::size_t late = 0;  ///< 晚于末条 IMU 的图像数。
  std::size_t gap = 0;  ///< 上次提交图像后没有新增 IMU 的图像数。
};

/**
 * @brief 读取 RAW 目录的索引和 IMU 表。
 * @param[in] directory RAW 根目录。
 * @return 校验后的记录。
 * @throws std::runtime_error 文件缺失或数据无效。
 */
RawDataset ReadRawDataset(const std::filesystem::path & directory);

/**
 * @brief 读取 EGO 标定并换算到 SI 单位。
 * @param[in] path 标定 YAML 路径。
 * @return 双目和 IMU 标定。
 * @throws std::runtime_error 标定不可读或无效。
 */
Calibration ReadCalibration(const std::filesystem::path & path);

/**
 * @brief 扣除原始测量的零偏并应用 IMU 内参矩阵。
 * @param[in] sample 使用 SI 单位的原始 IMU 测量。
 * @param[in] calibration 已校验的离线标定。
 * @return 标定 IMU 坐标系中的测量，保留原时间戳。
 */
RawImu CalibrateImuSample(const RawImu & sample, const Calibration & calibration);

/**
 * @brief 根据修正后的 IMU 时间生成回放顺序。
 * @param[in] dataset 已校验的 RAW 数据。
 * @param[in] imu_offset_sec 加到原 IMU 时间上的秒数。
 * @return 可用帧和跳帧统计。
 * @throws std::runtime_error 时间修正无效或超出范围。
 */
ReplaySchedule MakeReplaySchedule(const RawDataset & dataset, double imu_offset_sec);

}  // namespace nvidia::isaac_ros::visual_slam::offline

#endif  // ISAAC_ROS_CUVSLAM__OFFLINE__RAW_DATA_HPP_
