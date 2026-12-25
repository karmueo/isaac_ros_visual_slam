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
 * @file slam_from_raw.cpp
 * @brief 以本机 cuVSLAM 对 EGO RAW 执行离线双目惯性定位、建图并导出轨迹。
 */

#include <cuvslam/cuvslam2.h>

#include <chrono>
#include <cmath>
#include <ctime>
#include <iomanip>
#include <iostream>
#include <locale>
#include <optional>
#include <sstream>
#include <stdexcept>
#include <string_view>

#include <opencv2/imgcodecs.hpp>

#include "raw_data.hpp"
#include "trajectory.hpp"

namespace nvidia::isaac_ros::visual_slam::offline
{
namespace
{
namespace fs = std::filesystem;

/// 离线命令的输入和输出选项。
struct Options
{
  fs::path raw_dir;  ///< RAW 数据目录。
  fs::path calibration;  ///< 显式指定的标定文件。
  fs::path output_dir{"output"};  ///< 轨迹输出目录。
  TrajectoryFrame frame = TrajectoryFrame::Cam0;  ///< 轨迹参考的传感器。
  std::optional<double> imu_offset_sec;  ///< 显式指定的 IMU 时间修正量。
};

/// 命令行帮助文本。
constexpr char kUsage[] =
  "Usage: isaac_slam_from_raw --raw-dir DIRECTORY [--calib FILE]\n"
  "       [--trajectory-frame cam0|imu|both] [--output-dir DIRECTORY]\n"
  "       [--imu-time-offset-sec SECONDS]\n"
  "Default: --trajectory-frame cam0 --output-dir output\n";

/** @brief 读取并校验离线程序的命令行参数。 */
Options ParseOptions(int argc, char ** argv)
{
  Options options;  // 使用命令行覆盖的运行选项。
  for (int i = 1; i < argc; ++i) {
    const std::string_view option = argv[i];  // 当前参数名。
    if (i + 1 == argc || std::string_view(argv[i + 1]).substr(0, 2) == "--" ||
      argv[i + 1][0] == '\0')
    {
      throw std::runtime_error("Expected a value for " + std::string(option));
    }
    const std::string_view value = argv[++i];  // 当前参数值。
    if (option == "--raw-dir") {
      options.raw_dir = value;
    } else if (option == "--calib") {
      options.calibration = value;
    } else if (option == "--output-dir") {
      options.output_dir = value;
    } else if (option == "--trajectory-frame") {
      if (value == "cam0") {
        options.frame = TrajectoryFrame::Cam0;
      } else if (value == "imu") {
        options.frame = TrajectoryFrame::Imu;
      } else if (value == "both") {
        options.frame = TrajectoryFrame::Both;
      } else {
        throw std::runtime_error("--trajectory-frame must be cam0, imu or both");
      }
    } else if (option == "--imu-time-offset-sec") {
      std::istringstream input{std::string(value)};  // 时间偏移解析流。
      input.imbue(std::locale::classic());
      double offset = 0;  // 命令行给出的秒数。
      if (!(input >> offset) || !input.eof() || !std::isfinite(offset)) {
        throw std::runtime_error("--imu-time-offset-sec requires a finite number");
      }
      options.imu_offset_sec = offset;
    } else {
      throw std::runtime_error("Unknown option " + std::string(option));
    }
  }
  if (options.raw_dir.empty()) {
    throw std::runtime_error("--raw-dir is required (see --help)");
  }
  return options;
}

/** @brief 按显式路径、RAW 目录和父目录的顺序查找标定。 */
fs::path CalibrationPath(const fs::path & raw, const fs::path & explicit_path)
{
  if (!explicit_path.empty()) {
    return explicit_path;
  }
  const auto local = raw / "calib.yaml";  // 数据目录内的标定。
  const auto parent = raw.parent_path() / "calib.yaml";  // 相邻采集共享的标定。
  if (fs::is_regular_file(local)) {
    return local;
  }
  if (fs::is_regular_file(parent)) {
    return parent;
  }
  throw std::runtime_error(
          "Calibration not found at " + local.string() + " or " + parent.string() +
          ". Use --calib FILE");
}

/** @brief 以 RAW 目录名和运行开始的本地时间构造轨迹名。 */
std::string OutputStem(const fs::path & raw)
{
  const std::time_t now = std::chrono::system_clock::to_time_t(
    std::chrono::system_clock::now());  // 运行开始时间。
  std::tm local{};  // 本地年月日及时间。
  if (!::localtime_r(&now, &local)) {
    throw std::runtime_error("Cannot determine local time for trajectory filename");
  }
  std::ostringstream stem;  // 文件名公共前缀。
  stem.imbue(std::locale::classic());
  stem << raw.filename().string() << "_issaacvslam_" << std::put_time(&local, "%Y%m%d_%H%M%S");
  return stem.str();
}

/** @brief 将 Eigen 位姿转成 cuVSLAM 使用的 xyzw 四元数和平移。 */
cuvslam::Pose ToSdkPose(const Eigen::Isometry3d & transform)
{
  const auto rotation =
    Eigen::Quaternionf(transform.linear().cast<float>()).normalized();  // SDK 的单位四元数。
  const auto translation = transform.translation().cast<float>();  // 以米表示的平移。
  return {{rotation.x(), rotation.y(), rotation.z(), rotation.w()},
    {translation.x(), translation.y(), translation.z()}};
}

/** @brief 将 cuVSLAM 的有效 xyzw 位姿转为双精度刚体变换。 */
Eigen::Isometry3d FromSdkPose(const cuvslam::Pose & pose)
{
  const auto & q = pose.rotation;  // cuVSLAM 的 xyzw 四元数。
  const Eigen::Quaterniond rotation(q[3], q[0], q[1], q[2]);  // Eigen 使用 wxyz 构造。
  Eigen::Isometry3d transform = Eigen::Isometry3d::Identity();  // 待填充的位姿。
  transform.translation() = Eigen::Vector3d(
    pose.translation[0], pose.translation[1], pose.translation[2]);
  if (!rotation.coeffs().allFinite() || rotation.squaredNorm() == 0.0 ||
    !transform.translation().allFinite())
  {
    throw std::runtime_error("cuVSLAM returned a non-finite or invalid pose");
  }
  transform.linear() = rotation.normalized().toRotationMatrix();
  return transform;
}

/** @brief 用左相机、右相机和 IMU 标定配置 cuVSLAM rig。 */
cuvslam::Rig MakeRig(const Calibration & calibration, double imu_hz)
{
  cuvslam::Rig rig;  // 使用左相机光学坐标系的 rig。
  const auto & cam0_from_imu = calibration.cameras.front().camera_from_imu;  // IMU 外参。
  for (std::size_t i = 0; i < calibration.cameras.size(); ++i) {
    const auto & input = calibration.cameras[i];  // 当前相机的原始标定。
    cuvslam::Camera camera{};  // SDK 相机模型。
    camera.size = {input.width, input.height};
    camera.focal = {static_cast<float>(input.intrinsics[0]),
      static_cast<float>(input.intrinsics[1])};
    camera.principal = {static_cast<float>(input.intrinsics[2]),
      static_cast<float>(input.intrinsics[3])};
    camera.distortion.model = cuvslam::Distortion::Model::Fisheye;
    camera.distortion.parameters.assign(input.distortion.begin(), input.distortion.end());
    if (i != 0) {
      camera.rig_from_camera = ToSdkPose(cam0_from_imu * input.camera_from_imu.inverse());
    }
    rig.cameras.push_back(camera);
  }
  rig.imus.push_back({
        ToSdkPose(cam0_from_imu), static_cast<float>(calibration.gyro_noise),
        static_cast<float>(calibration.gyro_walk), static_cast<float>(calibration.accel_noise),
        static_cast<float>(calibration.accel_walk), static_cast<float>(imu_hz)});
  return rig;
}

/** @brief 将测量校正到标定的 IMU 坐标系，并按相机时间基准提交。 */
void RegisterImu(
  cuvslam::Odometry & odometry, const RawImu & sample, const Calibration & calibration,
  int64_t offset_ns)
{
  const auto corrected = CalibrateImuSample(sample, calibration);  // 已应用 IMU 内参的测量。
  cuvslam::ImuMeasurement measurement{};  // cuVSLAM 接收的 IMU 测量。
  measurement.timestamp_ns = corrected.time_ns + offset_ns;
  for (int axis = 0; axis < 3; ++axis) {
    measurement.angular_velocities[axis] = static_cast<float>(corrected.gyro[axis]);
    measurement.linear_accelerations[axis] = static_cast<float>(corrected.accel[axis]);
  }
  odometry.RegisterImuMeasurement(0, measurement);
}

/** @brief 解码一张左右拼接图，并跟踪同时间戳的双目图像。 */
cuvslam::PoseEstimate TrackImage(
  cuvslam::Odometry & odometry, const RawImage & frame, const CameraCalibration & camera)
{
  const cv::Mat stereo = cv::imread(
    frame.path.string(), cv::IMREAD_GRAYSCALE | cv::IMREAD_IGNORE_ORIENTATION);  // 原始拼接图。
  if (stereo.empty() || stereo.cols != 2 * camera.width || stereo.rows != camera.height) {
    throw std::runtime_error(
            "Cannot decode stereo image or dimensions disagree with calibration: " +
            frame.path.string());
  }
  // 独立连续的主机缓冲区，直到 Track 返回才释放。
  std::array<cv::Mat, 2> split;
  cuvslam::Odometry::ImageSet images(2);  // 当次跟踪的双目输入视图。
  for (std::size_t i = 0; i < images.size(); ++i) {
    split[i] = stereo(cv::Rect(static_cast<int>(i) * camera.width,
      0, camera.width, camera.height)).clone();
    auto & image = images[i];  // 单目的 SDK 图像视图。
    image.timestamp_ns = frame.time_ns;
    image.pixels = split[i].data;
    image.width = camera.width;
    image.height = camera.height;
    image.pitch = camera.width;
    image.camera_index = static_cast<uint32_t>(i);
    image.encoding = cuvslam::Image::Encoding::MONO;
    image.data_type = cuvslam::Image::DataType::UINT8;
    image.is_gpu_mem = false;
  }
  return odometry.Track(images);
}

/** @brief 按采集时间回放数据，取出 SLAM 最后的全帧位姿。 */
std::vector<StampedPose> RunSlam(
  const RawDataset & dataset, const Calibration & calibration, const ReplaySchedule & schedule)
{
  const double imu_hz = kNanosecondsPerSecond * static_cast<double>(dataset.imu.size() - 1) /
    (dataset.imu.back().time_ns - dataset.imu.front().time_ns);  // 原始测量的平均频率。
  std::cerr << "Input images=" << dataset.images.size() << " imu=" << dataset.imu.size() <<
    " imu_hz=" << imu_hz << " imu_offset_ns=" << schedule.imu_offset_ns <<
    " eligible=" << schedule.frames.size() << " skipped_early=" << schedule.early <<
    " skipped_late=" << schedule.late << " skipped_no_new_imu=" << schedule.gap << '\n';
  if (schedule.frames.empty()) {
    throw std::runtime_error("No camera frames covered by the corrected IMU timeline");
  }

  auto odometry_config = cuvslam::Odometry::GetDefaultConfig();  // 双目惯性里程计配置。
  odometry_config.odometry_mode = cuvslam::Odometry::OdometryMode::Inertial;
  odometry_config.async_sba = false;
  odometry_config.enable_observations_export = true;
  odometry_config.enable_landmarks_export = true;

  auto slam_config = cuvslam::Slam::GetDefaultConfig();  // 同步建图和回环配置。
  slam_config.sync_mode = true;
  slam_config.max_map_size = 0;

  cuvslam::WarmUpGPU();
  const auto rig = MakeRig(calibration, imu_hz);  // 双目和 IMU 几何关系。
  cuvslam::Odometry odometry(rig, odometry_config);  // 连续惯性跟踪。
  cuvslam::Slam slam(rig, odometry.GetPrimaryCameras(), slam_config);  // 全局 SLAM。
  std::size_t imu_index = 0;  // 下一条待提交的 IMU。
  std::size_t tracking_lost = 0;  // SDK 未给出里程计位姿的帧数。
  for (const auto & frame : schedule.frames) {
    for (; imu_index < frame.imu_end; ++imu_index) {
      RegisterImu(odometry, dataset.imu[imu_index], calibration, schedule.imu_offset_ns);
    }
    const auto estimate = TrackImage(
      odometry, dataset.images[frame.image_index], calibration.cameras.front());  // 当前帧定位。
    if (!estimate.world_from_rig) {
      ++tracking_lost;
      continue;
    }
    cuvslam::Odometry::State state;  // 传给 SLAM 的特征、相机图像和里程计状态。
    odometry.GetState(state);
    slam.Track(state);
  }

  std::vector<cuvslam::PoseStamped> history;  // 完成回环优化后查询的地图位姿。
  if (tracking_lost < schedule.frames.size()) {
    slam.GetAllSlamPoses(history);
  }
  std::vector<StampedPose> poses;  // 供轨迹导出的左相机位姿结果。
  poses.reserve(history.size());
  for (const auto & item : history) {
    poses.push_back({item.timestamp_ns, FromSdkPose(item.pose)});
  }
  std::cerr << "Processed images=" << schedule.frames.size() << " imu=" << imu_index <<
    " tracking_lost=" << tracking_lost << " slam_poses=" << poses.size() <<
    " gravity_available=" << std::boolalpha << odometry.GetLastGravity().has_value() << '\n';
  return poses;
}

/** @brief 加载输入、运行 SLAM 并写出所选轨迹。 */
void Run(const Options & options)
{
  if (!fs::is_directory(options.raw_dir)) {
    throw std::runtime_error("RAW directory does not exist: " + options.raw_dir.string());
  }
  const auto raw = fs::canonical(options.raw_dir);  // 规整 RAW 目录名与路径。
  const auto stem = OutputStem(raw);  // 写入的轨迹文件名前缀。
  const auto calibration_path = CalibrationPath(raw, options.calibration);  // 实际使用的标定。
  const auto calibration = ReadCalibration(calibration_path);  // 双目和 IMU 标定值。
  const auto dataset = ReadRawDataset(raw);  // RAW 相机与 IMU 数据。
  const auto schedule = MakeReplaySchedule(
    dataset, options.imu_offset_sec.value_or(calibration.imu_offset_sec));  // 回放顺序。
  const auto poses = RunSlam(dataset, calibration, schedule);  // 回环优化后的左相机位姿。
  const auto trajectories = WriteTrajectories(
    fs::absolute(options.output_dir), stem, options.frame, poses,
    calibration.cameras.front().camera_from_imu);  // 实际生成的文件。
  for (const auto & file : trajectories) {
    std::cout << file.string() << '\n';
  }
}

}  // namespace
}  // namespace nvidia::isaac_ros::visual_slam::offline

/**
 * @brief 执行离线命令。
 * @param[in] argc 参数个数。
 * @param[in] argv 参数列表。
 * @return 成功时返回 0，参数、数据、定位或写入失败时返回 1。
 */
int main(int argc, char ** argv)
{
  namespace offline = nvidia::isaac_ros::visual_slam::offline;
  if (argc == 2 && (std::string_view(argv[1]) == "--help" || std::string_view(argv[1]) == "-h")) {
    std::cout << offline::kUsage;
    return 0;
  }
  try {
    offline::Run(offline::ParseOptions(argc, argv));
    return 0;
  } catch (const std::exception & error) {
    std::cerr << "isaac_slam_from_raw: " << error.what() << '\n';
    return 1;
  }
}
