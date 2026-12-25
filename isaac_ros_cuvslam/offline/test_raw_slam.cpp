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
 * @file test_raw_slam.cpp
 * @brief 验证 RAW 数据选择、双目惯性标定、IMU 时序及 TUM 轨迹换算。
 */

#include <gtest/gtest.h>

#include <algorithm>
#include <cstdlib>
#include <fstream>
#include <iterator>
#include <limits>
#include <stdexcept>
#include <string>

#include "raw_data.hpp"
#include "trajectory.hpp"

namespace nvidia::isaac_ros::visual_slam::offline
{
namespace
{
namespace fs = std::filesystem;

/// 新版标定样例，包含可手算的双目外参和 IMU 内参。
constexpr char kCalibrationYaml[] =
  R"yaml(
cam0:
  T_cam_imu: [[1, 0, 0, 40], [0, 1, 0, 2], [0, 0, 1, -10], [0, 0, 0, 1]]
  timeshift_cam_imu: 0.0071688532182790322
  intrinsics: [680, 681, 960, 540]
  distortion_model: fisheye
  distortion_coeffs: [0.4, 0.1, -0.1, 0.07]
  resolution: [1920, 1080]
cam1:
  T_cam_imu: [[1, 0, 0, -60], [0, 1, 0, 2], [0, 0, 1, -10], [0, 0, 0, 1]]
  T_cam1_cam0: [[1, 0, 0, -100], [0, 1, 0, 0], [0, 0, 1, 0], [0, 0, 0, 1]]
  timeshift_cam_imu: 0.0071688532182790322
  intrinsics: [682, 683, 959, 539]
  distortion_model: fisheye
  distortion_coeffs: [0.41, 0.12, -0.12, 0.08]
  resolution: [1920, 1080]
imu:
  imu_model: scale-misalignment-no-gsens
  accelerometer_noise_density: 0.003
  accelerometer_random_walk: 0.005
  gyroscope_noise_density: 0.0004
  gyroscope_random_walk: 0.0006
  gyro_bias: [0.01, 0.02, 0.03]
  accel_bias: [0.1, -0.2, 0.3]
  M_acc: [[2, 0, 0], [1, 1, 0], [0, 1, 2]]
  M_gyro: [[2, 0, 0], [1, 3, 0], [0, 0, 1]]
  A_g_sensitivity: [[0, 0, 0], [0, 0, 0], [0, 0, 0]]
  C_gyro_i: [[0, -1, 0], [1, 0, 0], [0, 0, 1]]
)yaml";

/// 为每个测试提供独立的临时 RAW 目录和输出目录。
class RawSlamTest : public testing::Test
{
protected:
  /** @brief 创建隔离的测试目录。 */
  void SetUp() override
  {
    auto pattern = (fs::temp_directory_path() / "isaac_raw_slam.XXXXXX").string();  // 目录模板。
    const char * directory = ::mkdtemp(pattern.data());  // 新建测试目录。
    ASSERT_NE(directory, nullptr);
    root_ = directory;
  }

  /** @brief 删除当前测试生成的文件。 */
  void TearDown() override
  {
    if (!root_.empty()) {
      fs::remove_all(root_);
    }
  }

  /** @brief 写入测试输入，自动创建父目录。 */
  void Put(const fs::path & name, const std::string & content)
  {
    const auto path = root_ / name;  // 测试文件路径。
    fs::create_directories(path.parent_path());
    std::ofstream file(path);  // 测试输入流。
    file.exceptions(std::ios::failbit | std::ios::badbit);
    file << content;
    file.close();
  }

  /**
   * @brief 修改样例标定，检查解析错误是否包含文件路径和字段名。
   * @param[in] field 预期报错的完整字段名。
   * @param[in] original 待替换的片段，双目共有的值取最后一次出现（右相机）。
   * @param[in] replacement 制造无效标定的替换片段。
   */
  void ExpectInvalidCalibration(
    const char * field, const std::string & original, const std::string & replacement)
  {
    std::string yaml(kCalibrationYaml);  // 当前用例独立的标定副本。
    const auto position = yaml.rfind(original);  // 样例中待修改的位置。
    ASSERT_NE(position, std::string::npos) << original;
    yaml.replace(position, original.size(), replacement);

    const auto path = root_ / "calib.yaml";  // 待校验的标定文件。
    Put(path.filename(), yaml);
    try {
      ReadCalibration(path);
      FAIL() << "Expected invalid calibration field " << field;
    } catch (const std::runtime_error & error) {
      const std::string message(error.what());  // 解析器报告的错误。
      EXPECT_NE(message.find(path.string()), std::string::npos) << message;
      EXPECT_NE(message.find(field), std::string::npos) << message;
    }
  }

  fs::path root_;  ///< 当前测试专用目录。
};

/// 新格式使用 SI 零偏、嵌套噪声参数和相机时间基准。
TEST_F(RawSlamTest, ReadsNewStereoImuCalibration)
{
  Put("calib.yaml", kCalibrationYaml);
  const auto calibration = ReadCalibration(root_ / "calib.yaml");  // 解析后的标定。
  EXPECT_EQ(calibration.gyro_bias, Eigen::Vector3d(0.01, 0.02, 0.03));
  EXPECT_EQ(calibration.accel_bias, Eigen::Vector3d(0.1, -0.2, 0.3));
  EXPECT_DOUBLE_EQ(calibration.gyro_noise, 0.0004);
  EXPECT_DOUBLE_EQ(calibration.gyro_walk, 0.0006);
  EXPECT_DOUBLE_EQ(calibration.accel_noise, 0.003);
  EXPECT_DOUBLE_EQ(calibration.accel_walk, 0.005);
  EXPECT_DOUBLE_EQ(calibration.cameras[0].camera_from_imu.translation().x(), 0.04);
  EXPECT_DOUBLE_EQ(calibration.cameras[1].camera_from_imu.translation().x(), -0.06);

  const Eigen::Vector3d zero = Eigen::Vector3d::Zero();  // 本段只检查时间。
  const RawDataset dataset{
    {{1'000'000, {}}}, {{8'168'853, zero, zero}, {9'168'853, zero, zero}}};  // 测试时序。
  const auto schedule = MakeReplaySchedule(dataset, calibration.imu_offset_sec);  // 回放顺序。
  EXPECT_EQ(schedule.imu_offset_ns, -7'168'853);
  ASSERT_EQ(schedule.frames.size(), 1u);
  EXPECT_EQ(schedule.frames.front().imu_end, 1u);
}

/// 先减零偏，再按标定矩阵校正，包括陀螺坐标轴旋转。
TEST_F(RawSlamTest, CorrectsImuAxesAfterSubtractingBiases)
{
  Put("calib.yaml", kCalibrationYaml);
  const auto calibration = ReadCalibration(root_ / "calib.yaml");  // 手算样例的标定。
  const RawImu sample{42, {-3.99, 1.02, 3.03}, {4.1, 4.8, 11.3}};  // 带零偏的原始测量。
  const auto corrected = CalibrateImuSample(sample, calibration);  // 校正后的同一条测量。
  EXPECT_EQ(corrected.time_ns, sample.time_ns);
  EXPECT_TRUE(corrected.gyro.isApprox(Eigen::Vector3d(1, 2, 3), 1e-12));
  EXPECT_TRUE(corrected.accel.isApprox(Eigen::Vector3d(2, 3, 4), 1e-12));
}

/// 加速度计比例和非正交矩阵必须可逆。
TEST_F(RawSlamTest, RejectsSingularImuCalibration)
{
  ExpectInvalidCalibration("imu.M_acc", "[0, 1, 2]", "[0, 0, 0]");
}

/// 正交的镜像变换同样不可用作陀螺仪旋转。
TEST_F(RawSlamTest, RejectsReflectedGyroAxes)
{
  ExpectInvalidCalibration("imu.C_gyro_i", "[0, -1, 0]", "[0, 1, 0]");
}

/// 无加速度敏感项的陀螺仪模型必须拒绝非零敏感系数。
TEST_F(RawSlamTest, RejectsNonzeroGyroSensitivity)
{
  ExpectInvalidCalibration("imu.A_g_sensitivity", "[0, 0, 0]", "[0, 0, 0.01]");
}

/// 拼接图的两路相机必须共享 IMU 时间修正。
TEST_F(RawSlamTest, RejectsConflictingStereoTimeShifts)
{
  ExpectInvalidCalibration("cam1.timeshift_cam_imu", "0.0071688532182790322", "0.008");
}

/// 直接标定和两路相机到 IMU 外参必须给出一致的双目变换。
TEST_F(RawSlamTest, RejectsConflictingStereoExtrinsics)
{
  ExpectInvalidCalibration("cam1.T_cam1_cam0", "-100]", "-90]");
}

/// 读表时通过列名定位字段，并以整对文件为单位选择目录。
TEST_F(RawSlamTest, PrefersCompleteAlignedPair)
{
  // 仅校验图像索引，本测试无需解码像素。
  Put("images/test.png", "placeholder");
  Put("aligned/image_timestamps.txt", "image_file,cam_time_ns\ntest.png,1\n");
  Put("image_timestamps.txt", "# header\r\ncam_time_ns,extra,image_file\r\n18,NA,test.png\r\n");
  const std::string imu =
    "time_ns,gyro_x_rad_s,gyro_y_rad_s,gyro_z_rad_s,acc_x_m_s2,acc_y_m_s2,acc_z_m_s2\n"
    "12,1,2,3,4,5,6\n20,7,8,9,10,11,12\n";  // 两个有序测量。
  Put("imu.csv", imu);

  const auto fallback = ReadRawDataset(root_);  // aligned 只有时间表，使用根目录文件对。
  ASSERT_EQ(fallback.images.size(), 1u);
  EXPECT_EQ(fallback.images.front().time_ns, 18);
  ASSERT_EQ(fallback.imu.size(), 2u);
  EXPECT_EQ(fallback.imu.front().gyro, Eigen::Vector3d(1, 2, 3));
  EXPECT_EQ(fallback.imu.back().accel, Eigen::Vector3d(10, 11, 12));

  Put("aligned/imu.csv", imu);
  EXPECT_EQ(ReadRawDataset(root_).images.front().time_ns, 1);
  Put("aligned/image_timestamps.txt", "image_file,cam_time_ns\ntest.png,1\ntest.png,1\n");
  EXPECT_THROW(ReadRawDataset(root_), std::runtime_error);
}

/// 时间修正改变相机与 IMU 的先后，同一时间先使用 IMU。
TEST_F(RawSlamTest, SchedulesCorrectedImuAndCountsUncoveredFrames)
{
  const Eigen::Vector3d zero = Eigen::Vector3d::Zero();  // 本测试只检查时间。
  const RawDataset dataset{
    {{5, {}}, {7, {}}, {11, {}}, {17, {}}, {28, {}}, {30, {}}},
    {{10, zero, zero}, {20, zero, zero}, {31, zero, zero}}};  // 测试时间序列，单位纳秒。
  const auto schedule = MakeReplaySchedule(dataset, -3e-9);  // 使 IMU 与部分图像同刻。
  EXPECT_EQ(schedule.imu_offset_ns, -3);
  EXPECT_EQ(schedule.early, 1u);
  EXPECT_EQ(schedule.gap, 1u);
  EXPECT_EQ(schedule.late, 1u);
  ASSERT_EQ(schedule.frames.size(), 3u);
  EXPECT_EQ(schedule.frames[0].image_index, 1u);
  EXPECT_EQ(schedule.frames[0].imu_end, 1u);
  EXPECT_EQ(schedule.frames[1].image_index, 3u);
  EXPECT_EQ(schedule.frames[1].imu_end, 2u);
  EXPECT_EQ(schedule.frames[2].image_index, 4u);
  EXPECT_EQ(schedule.frames[2].imu_end, 3u);
}

/// 负偏移可以使零起点的首条 IMU 早于零，后续覆盖仍可用于回放。
TEST_F(RawSlamTest, SchedulesZeroBasedTimestampsWithNegativeOffset)
{
  const Eigen::Vector3d zero = Eigen::Vector3d::Zero();  // 本测试只检查时间。
  const RawDataset dataset{
    {{0, {}}, {5, {}}, {15, {}}, {25, {}}},
    {{0, zero, zero}, {10, zero, zero}, {20, zero, zero}, {30, zero, zero}}};
  const auto schedule = MakeReplaySchedule(dataset, -10e-9);  // IMU 修正后从 -10 ns 开始。
  EXPECT_EQ(schedule.imu_offset_ns, -10);
  EXPECT_EQ(schedule.early, 0u);
  EXPECT_EQ(schedule.gap, 1u);
  EXPECT_EQ(schedule.late, 1u);
  ASSERT_EQ(schedule.frames.size(), 2u);
  EXPECT_EQ(schedule.frames[0].image_index, 0u);
  EXPECT_EQ(schedule.frames[0].imu_end, 2u);
  EXPECT_EQ(schedule.frames[1].image_index, 2u);
  EXPECT_EQ(schedule.frames[1].imu_end, 3u);
}

/// 正偏移不能使 IMU 时间超出有符号纳秒范围。
TEST_F(RawSlamTest, RejectsTimestampOverflow)
{
  const Eigen::Vector3d zero = Eigen::Vector3d::Zero();  // 本测试只检查时间。
  const RawDataset dataset{
    {{0, {}}}, {{0, zero, zero}, {std::numeric_limits<int64_t>::max(), zero, zero}}};
  EXPECT_THROW(MakeReplaySchedule(dataset, 1e-9), std::runtime_error);
}

/// 两种输出各自首帧归零，同时保留带旋转和杆臂的 IMU 位姿变化。
TEST_F(RawSlamTest, ExportsDistinctSensorFramesAtNanosecondPrecision)
{
  constexpr double kQuarterTurn = 1.57079632679489661923;  // 90 度旋转，单位弧度。
  // 首帧位姿。
  const Eigen::Isometry3d origin =
    Eigen::Translation3d(3, -4, 2) * Eigen::AngleAxisd(0.3, Eigen::Vector3d::UnitY());
  const Eigen::Isometry3d cam0_change =
    Eigen::Translation3d(2, 1, 0) *
    Eigen::AngleAxisd(kQuarterTurn, Eigen::Vector3d::UnitZ());  // 左相机相对运动。
  const Eigen::Isometry3d cam0_from_imu =
    Eigen::Translation3d(1, 0, 0) *
    Eigen::AngleAxisd(kQuarterTurn, Eigen::Vector3d::UnitX());  // 带平移的 IMU 外参。
  const std::vector<StampedPose> poses{
    {1'794'898'528'384'448'979, origin},
    {1'794'898'528'384'448'980, origin * cam0_change}};  // 两条仅相差 1 ns 的模拟位姿。
  const auto paths = WriteTrajectories(
    root_, "test", TrajectoryFrame::Both, poses, cam0_from_imu);  // 左相机和 IMU 输出。
  ASSERT_EQ(paths.size(), 2u);
  EXPECT_EQ(paths[0].filename(), "test_trajectory.txt");
  EXPECT_EQ(paths[1].filename(), "test_imu_trajectory.txt");

  const std::array<Eigen::Vector3d, 2> expected_translation{
    Eigen::Vector3d(2, 1, 0), Eigen::Vector3d(1, 0, -2)};  // 各传感器的手算平移。
  const std::array<Eigen::Vector3d, 2> expected_axis{
    Eigen::Vector3d::UnitZ(), Eigen::Vector3d::UnitY()};  // 各传感器的手算旋转轴。
  for (std::size_t i = 0; i < paths.size(); ++i) {
    std::ifstream file(paths[i]);  // 待读取的 TUM 文件。
    std::string first;  // 精确比较首条时间戳和单位位姿。
    ASSERT_TRUE(std::getline(file, first));
    EXPECT_EQ(first, "1794898528.384448979 0 0 0 0 0 0 1");
    std::string stamp;  // 读取第二条记录的时间。
    Eigen::Vector3d translation;  // 第二条记录的平移。
    Eigen::Quaterniond rotation;  // 第二条记录的姿态。
    ASSERT_TRUE(static_cast<bool>(file >> stamp >> translation.x() >> translation.y() >>
      translation.z() >> rotation.x() >> rotation.y() >> rotation.z() >> rotation.w()));
    EXPECT_EQ(stamp, "1794898528.384448980");
    EXPECT_TRUE(translation.isApprox(expected_translation[i], 1e-12));
    EXPECT_TRUE(rotation.toRotationMatrix().isApprox(
      Eigen::AngleAxisd(kQuarterTurn, expected_axis[i]).toRotationMatrix(), 1e-12));
  }

  const auto imu_only = WriteTrajectories(
    root_, "imu_only", TrajectoryFrame::Imu, poses, cam0_from_imu);  // 单独导出 IMU 的命名。
  ASSERT_EQ(imu_only.size(), 1u);
  EXPECT_EQ(imu_only.front().filename(), "imu_only_trajectory.txt");
  std::ifstream single(imu_only.front());  // 单输出模式的 IMU 内容。
  std::ifstream paired(paths.back());  // 同一批位姿在双输出模式下的 IMU 内容。
  ASSERT_TRUE(single && paired);
  EXPECT_TRUE(std::equal(
    std::istreambuf_iterator<char>(single), {}, std::istreambuf_iterator<char>(paired), {}));
}

/// 第二条轨迹重名时，收回本次写出的文件并保留原文件。
TEST_F(RawSlamTest, RollsBackBothWhenTheImuFileExists)
{
  const auto identity = Eigen::Isometry3d::Identity();  // 模拟首个有效位姿。
  Put("test_imu_trajectory.txt", "existing\n");
  EXPECT_THROW(
    WriteTrajectories(root_, "test", TrajectoryFrame::Both, {{0, identity}}, identity),
    fs::filesystem_error);
  EXPECT_FALSE(fs::exists(root_ / "test_trajectory.txt"));
  std::ifstream existing(root_ / "test_imu_trajectory.txt");  // 读回原文件内容。
  std::string line;  // 原文件第一行。
  ASSERT_TRUE(std::getline(existing, line));
  EXPECT_EQ(line, "existing");
}

}  // namespace
}  // namespace nvidia::isaac_ros::visual_slam::offline
