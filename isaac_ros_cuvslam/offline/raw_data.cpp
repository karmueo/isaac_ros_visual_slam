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
 * @file raw_data.cpp
 * @brief 解析 EGO 的 RAW 对齐表与标定，并在纳秒时间域安排回放。
 */

#include "raw_data.hpp"

#include <Eigen/LU>
#include <yaml-cpp/yaml.h>

#include <algorithm>
#include <charconv>
#include <cmath>
#include <fstream>
#include <limits>
#include <locale>
#include <sstream>
#include <stdexcept>
#include <string>
#include <string_view>
#include <unordered_set>

namespace nvidia::isaac_ros::visual_slam::offline
{
namespace fs = std::filesystem;
namespace
{

/** @brief 去掉表格字段首尾的空白。 */
std::string_view Trim(std::string_view field)
{
  // 对齐表中的空白字符，包含 Windows 换行中的 CR。
  constexpr char kWhitespace[] = " \t\r";
  const auto first = field.find_first_not_of(kWhitespace);  // 首个非空白字符。
  if (first == std::string_view::npos) {
    return {};
  }
  return field.substr(first, field.find_last_not_of(kWhitespace) - first + 1);
}

/** @brief 拆分采集器生成的无引号 CSV 行，保留空字段。 */
std::vector<std::string_view> SplitRow(std::string_view line)
{
  std::vector<std::string_view> fields;  // 当前行字段，引用输入缓冲区。
  auto comma = line.find(',');  // 下一个字段分隔符。
  while (comma != std::string_view::npos) {
    fields.push_back(Trim(line.substr(0, comma)));
    line.remove_prefix(comma + 1);
    comma = line.find(',');
  }
  fields.push_back(Trim(line));
  return fields;
}

/** @brief 按表头找出所需列，逐行交给调用方并带上文件及行号。 */
template<std::size_t N, typename ReadRow>
void ReadTable(
  const fs::path & path, const std::array<std::string_view, N> & required, ReadRow read_row)
{
  std::ifstream stream(path);  // 对齐表输入流。
  if (!stream) {
    throw std::runtime_error("Cannot open " + path.string());
  }
  std::string line;  // 当前 CSV 行。
  std::size_t line_number = 0;  // 物理行号。
  std::size_t column_count = 0;  // 表头字段总数，零表示表头尚未读取。
  std::array<std::size_t, N> columns{};  // 所需字段在表中的位置。
  while (std::getline(stream, line)) {
    ++line_number;
    const auto trimmed = Trim(line);  // 去除外围空白的整行。
    if (trimmed.empty() || trimmed.front() == '#') {
      continue;
    }
    const auto fields = SplitRow(trimmed);  // 当前行拆分后的字段。
    const auto context = path.string() + ":" + std::to_string(line_number);  // 错误定位。
    if (column_count == 0) {
      column_count = fields.size();
      const std::unordered_set<std::string_view> names(fields.begin(), fields.end());  // 唯一列名。
      if (names.size() != column_count) {
        throw std::runtime_error(context + ": duplicate column name");
      }
      for (std::size_t i = 0; i < N; ++i) {
        const auto column = std::find(fields.begin(), fields.end(), required[i]);  // 所需列。
        if (column == fields.end()) {
          throw std::runtime_error(context + ": missing column " + std::string(required[i]));
        }
        columns[i] = static_cast<std::size_t>(column - fields.begin());
      }
      continue;
    }
    if (fields.size() != column_count) {
      throw std::runtime_error(context + ": unexpected column count");
    }
    read_row(fields, columns, context);
  }
  if (stream.bad() || column_count == 0) {
    throw std::runtime_error("Empty or unreadable table: " + path.string());
  }
}

/** @brief 解析严格递增的非负纳秒时间戳。 */
int64_t ReadTimestamp(std::string_view field, int64_t previous, const std::string & context)
{
  int64_t time_ns = -1;  // 当前记录时间。
  const char * end = field.data() + field.size();  // 字段尾后位置。
  const auto result = std::from_chars(field.data(), end, time_ns);  // 整数解析结果。
  if (result.ec != std::errc{} || result.ptr != end || time_ns <= previous) {
    throw std::runtime_error(context + ": expected a strictly increasing non-negative timestamp");
  }
  return time_ns;
}

/** @brief 解析使用小数点的有限数值。 */
double ReadNumber(std::string_view field, const std::string & context)
{
  std::istringstream stream{std::string(field)};  // 单字段解析流。
  stream.imbue(std::locale::classic());
  double value = 0.0;  // 解析出的传感器测量值。
  if (!(stream >> value) || !stream.eof() || !std::isfinite(value)) {
    throw std::runtime_error(context + ": invalid numeric value " + std::string(field));
  }
  return value;
}

/** @brief 校验相对于 images/ 的图像路径并确认文件存在。 */
fs::path ResolveImage(
  const fs::path & images, std::string_view field, const std::string & context)
{
  const fs::path relative(field);  // CSV 中记录的相对路径。
  if (field.empty() || field == "NA" || field == "-1" || relative.is_absolute() ||
    std::find(relative.begin(), relative.end(), "..") != relative.end())
  {
    throw std::runtime_error(context + ": invalid path relative to images/");
  }
  const fs::path path = images / relative;  // 图像的实际路径。
  if (!fs::is_regular_file(path)) {
    throw std::runtime_error(context + ": image does not exist: " + path.string());
  }
  return path;
}

/** @brief 读取有限的 YAML 数值，并在错误中保留字段名。 */
double ReadCalibrationNumber(const YAML::Node & node, const std::string & name)
{
  const double value = node.as<double>(std::numeric_limits<double>::quiet_NaN());  // 标定数值。
  if (!std::isfinite(value)) {
    throw std::runtime_error("Expected a finite number in calibration field " + name);
  }
  return value;
}

/** @brief 读取定长、数值有限的 YAML 序列。 */
template<std::size_t N>
std::array<double, N> ReadArray(const YAML::Node & node, const std::string & name)
{
  if (!node || !node.IsSequence() || node.size() != N) {
    throw std::runtime_error("Invalid calibration field " + name);
  }
  std::array<double, N> values{};  // 校验后的参数顺序。
  for (std::size_t i = 0; i < N; ++i) {
    values[i] = ReadCalibrationNumber(node[i], name);
  }
  return values;
}

/** @brief 按 YAML 的行顺序读取定长方阵。 */
template<int Size>
Eigen::Matrix<double, Size, Size> ReadMatrix(const YAML::Node & node, const std::string & name)
{
  if (!node || !node.IsSequence() || node.size() != Size) {
    throw std::runtime_error("Invalid calibration field " + name);
  }
  Eigen::Matrix<double, Size, Size> matrix;  // 待填充的标定矩阵。
  for (int row = 0; row < Size; ++row) {
    const auto values = ReadArray<Size>(node[row], name);  // 当前行的数值。
    matrix.row(row) = Eigen::Map<const Eigen::Matrix<double, 1, Size>>(values.data());
  }
  return matrix;
}

/** @brief 判断矩阵是否在标定容差内满足正交且行列式为 1。 */
bool IsRotation(const Eigen::Matrix3d & rotation)
{
  return (rotation.transpose() * rotation).isApprox(Eigen::Matrix3d::Identity(), 1e-5) &&
         std::abs(rotation.determinant() - 1.0) <= 1e-5;
}

/** @brief 读取刚体外参，将平移单位从毫米换算为米。 */
Eigen::Isometry3d ReadTransform(const YAML::Node & node, const std::string & name)
{
  Eigen::Isometry3d transform(ReadMatrix<4>(node, name));  // 待规范化的外参。
  const Eigen::Matrix3d rotation = transform.linear();  // 外参旋转。
  if (!IsRotation(rotation) ||
    !transform.matrix().row(3).isApprox(Eigen::RowVector4d(0, 0, 0, 1), 1e-10))
  {
    throw std::runtime_error(name + " must be a rigid transform");
  }
  transform.linear() = Eigen::Quaterniond(rotation).normalized().toRotationMatrix();
  transform.translation() *= 0.001;
  return transform;
}

/** @brief 读取一台相机的鱼眼标定，将外参的毫米换算为米。 */
CameraCalibration ReadCamera(const YAML::Node & node, const std::string & name)
{
  if (!node || !node.IsMap()) {
    throw std::runtime_error("Expected a calibration mapping for " + name);
  }
  if (node["distortion_model"].as<std::string>("") != "fisheye") {
    throw std::runtime_error(name + ": expected fisheye distortion model");
  }
  CameraCalibration camera{};  // 待填充的单目标定。
  const auto dimensions = ReadArray<2>(node["resolution"], name + ".resolution");  // 宽高。
  for (const double dimension : dimensions) {
    if (dimension < 1 || dimension > std::numeric_limits<int>::max() / 2 ||
      std::floor(dimension) != dimension)
    {
      throw std::runtime_error(name + ": resolution must contain positive integer dimensions");
    }
  }
  camera.width = static_cast<int>(dimensions[0]);
  camera.height = static_cast<int>(dimensions[1]);
  camera.intrinsics = ReadArray<4>(node["intrinsics"], name + ".intrinsics");
  camera.distortion = ReadArray<4>(node["distortion_coeffs"], name + ".distortion_coeffs");
  if (camera.intrinsics[0] <= 0.0 || camera.intrinsics[1] <= 0.0) {
    throw std::runtime_error(name + ": focal lengths must be positive");
  }

  camera.camera_from_imu = ReadTransform(node["T_cam_imu"], name + ".T_cam_imu");
  return camera;
}

/** @brief 读取必须为正的有限 IMU 噪声参数。 */
double ReadNoise(const YAML::Node & imu, const char * name)
{
  const std::string field = std::string("imu.") + name;  // 噪声参数的完整字段名。
  const double value = ReadCalibrationNumber(imu[name], field);  // 标定噪声值。
  if (value <= 0.0) {
    throw std::runtime_error("Expected a positive value in calibration field " + field);
  }
  return value;
}

/** @brief 求 IMU 内参矩阵的逆，并定位不可逆或溢出的标定矩阵。 */
Eigen::Matrix3d InvertImuMatrix(const Eigen::Matrix3d & matrix, const char * name)
{
  if (matrix.allFinite()) {
    const Eigen::FullPivLU<Eigen::Matrix3d> decomposition(matrix);  // 带主元的可逆性检查。
    if (decomposition.isInvertible()) {
      const Eigen::Matrix3d inverse = decomposition.inverse();  // 实际用于测量校正的矩阵。
      if (inverse.allFinite()) {
        return inverse;
      }
    }
  }
  throw std::runtime_error(std::string("Expected a finite invertible matrix in ") + name);
}

/** @brief 校验时间修正范围并换算为整数纳秒。 */
int64_t OffsetToNanoseconds(double seconds, const char * name)
{
  if (!std::isfinite(seconds) || std::abs(seconds) > 10.0) {
    throw std::runtime_error(std::string(name) + " must be finite and within +/-10 seconds");
  }
  return std::llround(seconds * kNanosecondsPerSecond);
}

/**
 * @brief 校验双目几何关系，并将两路相机共有的时间偏移换到相机时间轴。
 * @param[in] yaml 标定文件根节点。
 * @param[in,out] calibration 写入双目标定及 IMU 时间修正量。
 * @throws std::runtime_error 相机标定无效或两路标定不一致。
 */
void ReadStereoCalibration(const YAML::Node & yaml, Calibration & calibration)
{
  const auto cam0 = yaml["cam0"];  // 左相机 YAML 节点。
  const auto cam1 = yaml["cam1"];  // 右相机 YAML 节点。
  calibration.cameras = {ReadCamera(cam0, "cam0"), ReadCamera(cam1, "cam1")};
  const auto & left = calibration.cameras[0];  // 左目标定。
  const auto & right = calibration.cameras[1];  // 右目标定。
  if (left.width != right.width || left.height != right.height) {
    throw std::runtime_error("Left and right calibration resolutions must match");
  }
  const auto stereo = right.camera_from_imu * left.camera_from_imu.inverse();  // 左到右外参。
  if (stereo.translation().norm() < 1e-6) {
    throw std::runtime_error("Calibration has a zero stereo baseline");
  }
  const auto stereo_field =
    ReadTransform(cam1["T_cam1_cam0"], "cam1.T_cam1_cam0");  // 文件中的直接双目外参。
  if (!stereo.linear().isApprox(stereo_field.linear(), 1e-5) ||
    (stereo.translation() - stereo_field.translation()).norm() > 1e-5)
  {
    throw std::runtime_error("cam1.T_cam1_cam0 disagrees with the two T_cam_imu transforms");
  }

  // YAML 给出 t_imu = t_cam + timeshift，回放把 IMU 时间换到相机时钟。
  const double left_shift =  // 左相机到 IMU 的时间偏移（秒）。
    ReadCalibrationNumber(cam0["timeshift_cam_imu"], "cam0.timeshift_cam_imu");
  const double right_shift =  // 右相机到 IMU 的时间偏移（秒）。
    ReadCalibrationNumber(cam1["timeshift_cam_imu"], "cam1.timeshift_cam_imu");
  if (OffsetToNanoseconds(left_shift, "cam0.timeshift_cam_imu") !=
    OffsetToNanoseconds(right_shift, "cam1.timeshift_cam_imu"))
  {
    throw std::runtime_error("cam1.timeshift_cam_imu must agree with cam0.timeshift_cam_imu");
  }
  calibration.imu_offset_sec = -left_shift;
}

/**
 * @brief 读取 IMU 零偏和噪声，预计算每条测量共用的校正矩阵。
 * @param[in] imu 标定文件中的 IMU 节点。
 * @param[in,out] calibration 写入 IMU 参数，保留双目标定和时间修正量。
 * @throws std::runtime_error IMU 模型不支持或标定参数无效。
 */
void ReadImuCalibration(const YAML::Node & imu, Calibration & calibration)
{
  if (!imu || !imu.IsMap()) {
    throw std::runtime_error("Expected a calibration mapping for imu");
  }
  if (imu["imu_model"].as<std::string>("") != "scale-misalignment-no-gsens") {
    throw std::runtime_error("imu.imu_model must be scale-misalignment-no-gsens");
  }
  const auto gyro = ReadArray<3>(imu["gyro_bias"], "imu.gyro_bias");  // rad/s。
  const auto accel = ReadArray<3>(imu["accel_bias"], "imu.accel_bias");  // m/s²。
  calibration.gyro_bias = Eigen::Map<const Eigen::Vector3d>(gyro.data());
  calibration.accel_bias = Eigen::Map<const Eigen::Vector3d>(accel.data());
  calibration.gyro_noise = ReadNoise(imu, "gyroscope_noise_density");
  calibration.gyro_walk = ReadNoise(imu, "gyroscope_random_walk");
  calibration.accel_noise = ReadNoise(imu, "accelerometer_noise_density");
  calibration.accel_walk = ReadNoise(imu, "accelerometer_random_walk");

  const auto accel_matrix = ReadMatrix<3>(imu["M_acc"], "imu.M_acc");  // 加速度计内参。
  const auto gyro_matrix = ReadMatrix<3>(imu["M_gyro"], "imu.M_gyro");  // 陀螺仪内参。
  const auto gyro_from_imu =
    ReadMatrix<3>(imu["C_gyro_i"], "imu.C_gyro_i");  // IMU 到陀螺仪轴向的旋转。
  if (!IsRotation(gyro_from_imu)) {
    throw std::runtime_error("imu.C_gyro_i must be a rotation matrix");
  }
  if (!ReadMatrix<3>(imu["A_g_sensitivity"], "imu.A_g_sensitivity").isZero(0.0)) {
    throw std::runtime_error("imu.A_g_sensitivity must be zero for scale-misalignment-no-gsens");
  }
  calibration.accel_correction = InvertImuMatrix(accel_matrix, "imu.M_acc");
  calibration.gyro_correction = InvertImuMatrix(gyro_matrix * gyro_from_imu, "imu.M_gyro");
}

}  // namespace

/** @brief 读取图像索引和未经软件时间修正的 IMU 测量。 */
RawDataset ReadRawDataset(const fs::path & directory)
{
  const auto images_path = directory / "images";  // 拼接图像目录。
  if (!fs::is_directory(images_path)) {
    throw std::runtime_error("Expected images directory: " + images_path.string());
  }
  auto tables = directory / "aligned";  // 优先使用采集器的对齐结果目录。
  if (!fs::is_regular_file(tables / "image_timestamps.txt") ||
    !fs::is_regular_file(tables / "imu.csv"))
  {
    tables = directory;
  }

  RawDataset dataset;  // 读取后的图像和 IMU 序列。
  const auto image_table = tables / "image_timestamps.txt";  // 相机记录表。
  const auto imu_table = tables / "imu.csv";  // IMU 测量表。
  ReadTable<2>(
    image_table, {"image_file", "cam_time_ns"},
    [&](const auto & fields, const auto & columns, const auto & context) {
      // 上一帧的相机时间。
      const auto previous = dataset.images.empty() ? -1 : dataset.images.back().time_ns;
      dataset.images.push_back({
        ReadTimestamp(fields[columns[1]], previous, context),
        ResolveImage(images_path, fields[columns[0]], context)});
    });
  ReadTable<7>(
    imu_table, {"time_ns", "gyro_x_rad_s", "gyro_y_rad_s", "gyro_z_rad_s",
      "acc_x_m_s2", "acc_y_m_s2", "acc_z_m_s2"},
    [&](const auto & fields, const auto & columns, const auto & context) {
      // 上一条 IMU 测量时间。
      const auto previous = dataset.imu.empty() ? -1 : dataset.imu.back().time_ns;
      RawImu sample;  // 当前行的 IMU 测量。
      sample.time_ns = ReadTimestamp(fields[columns[0]], previous, context);
      for (int axis = 0; axis < 3; ++axis) {
        sample.gyro[axis] = ReadNumber(fields[columns[axis + 1]], context);
        sample.accel[axis] = ReadNumber(fields[columns[axis + 4]], context);
      }
      dataset.imu.push_back(sample);
    });
  if (dataset.images.empty()) {
    throw std::runtime_error("No camera frames in " + image_table.string());
  }
  if (dataset.imu.size() < 2) {
    throw std::runtime_error("At least two IMU samples are required in " + imu_table.string());
  }
  return dataset;
}

/**
 * @brief 按双目、IMU 的顺序解析 EGO 标定，并为错误附上文件路径。
 * @param[in] path 标定 YAML 路径。
 * @return 已校验的双目与 IMU 标定。
 * @throws std::runtime_error 文件不可读或标定无效。
 */
Calibration ReadCalibration(const fs::path & path)
{
  try {
    const auto yaml = YAML::LoadFile(path.string());  // 标定文件根节点。
    Calibration calibration{};  // 待填充的双目和 IMU 标定。
    ReadStereoCalibration(yaml, calibration);
    ReadImuCalibration(yaml["imu"], calibration);
    return calibration;
  } catch (const std::exception & error) {
    throw std::runtime_error(path.string() + ": " + error.what());
  }
}

/** @brief 扣除零偏并校正 IMU 测量的比例和轴向，保留原时间戳。 */
RawImu CalibrateImuSample(const RawImu & sample, const Calibration & calibration)
{
  return {sample.time_ns,
    calibration.gyro_correction * (sample.gyro - calibration.gyro_bias),
    calibration.accel_correction * (sample.accel - calibration.accel_bias)};
}

/** @brief 依次选出有 IMU 覆盖且有新增测量的相机帧。 */
ReplaySchedule MakeReplaySchedule(const RawDataset & dataset, double imu_offset_sec)
{
  const auto offset = OffsetToNanoseconds(imu_offset_sec, "IMU time offset");  // 纳秒修正量。
  if (dataset.imu.empty()) {
    throw std::runtime_error("Cannot schedule frames without IMU samples");
  }
  ReplaySchedule schedule{};  // 回放计划和跳帧统计。
  schedule.imu_offset_ns = offset;
  // 原始时间非负，负偏移可能产生合法的负时间，只有正偏移需要检查上溢。
  if (offset > 0 && dataset.imu.back().time_ns > std::numeric_limits<int64_t>::max() - offset) {
    throw std::runtime_error("IMU time offset puts a timestamp outside the int64 range");
  }
  const auto first = dataset.imu.front().time_ns + offset;  // IMU 覆盖起点。
  const auto last = dataset.imu.back().time_ns + offset;  // IMU 覆盖终点。
  std::size_t imu_end = 0;  // 已分配 IMU 测量的尾后位置。
  for (std::size_t image_index = 0; image_index < dataset.images.size(); ++image_index) {
    const auto time = dataset.images[image_index].time_ns;  // 当前图像时间。
    if (time < first) {
      ++schedule.early;
      continue;
    }
    if (time > last) {
      ++schedule.late;
      continue;
    }
    const auto previous_end = imu_end;  // 上次提交后已分配的测量位置。
    while (imu_end < dataset.imu.size() && dataset.imu[imu_end].time_ns + offset <= time) {
      ++imu_end;
    }
    if (imu_end == previous_end) {
      ++schedule.gap;
      continue;
    }
    schedule.frames.push_back({image_index, imu_end});
  }
  return schedule;
}

}  // namespace nvidia::isaac_ros::visual_slam::offline
