<!-- 本文说明如何在本机编译并运行 RAW 离线双目惯性 SLAM。 -->

# RAW 离线双目惯性 SLAM 使用说明

`isaac_slam_from_raw` 读取 EGO 采集的左右拼接图像及对齐后的 IMU，通过 cuVSLAM 跟踪、建图和回环优化，输出 TUM 轨迹。

## 本机编译

在本仓库根目录执行。需要 NVIDIA GPU、驱动和 CUDA Toolkit，以及 C++17 编译器、CMake 3.22.1 或更新版本、Ninja、Git、Git LFS、OpenCV、Eigen 和 yaml-cpp。运行单元测试还需要 GoogleTest。首次编译会下载 cuVSLAM 固定版本及其依赖。

```bash
# Ubuntu 上的编译依赖。CUDA Toolkit 和 NVIDIA 驱动由宿主机提供。
sudo apt install g++ cmake ninja-build git git-lfs libopencv-dev libeigen3-dev libyaml-cpp-dev libgtest-dev

git submodule update --init --recursive cuvslam
env -u LD_LIBRARY_PATH cmake -S isaac_ros_cuvslam/offline -B build/raw-slam -G Ninja \
  -DCMAKE_BUILD_TYPE=Release -DCUDAToolkit_ROOT=/usr/local/cuda -DCMAKE_PREFIX_PATH=/usr
env -u LD_LIBRARY_PATH CMAKE_BUILD_PARALLEL_LEVEL=8 cmake --build build/raw-slam
env -u LD_LIBRARY_PATH ctest --test-dir build/raw-slam --output-on-failure
```

按本机的 CUDA 安装位置调整 `CUDAToolkit_ROOT`。只构建运行程序时，可以配置 `-DBUILD_TESTING=OFF` 跳过 GoogleTest。`CMAKE_PREFIX_PATH=/usr` 优先查找系统开发包，`env -u LD_LIBRARY_PATH` 让子进程使用系统运行库。如果旧 Conda 仍引发 `GLIBCXX_3.4.32 not found`，改用新的构建目录重新配置，以清除缓存的依赖路径。

## 运行 test3

```bash
env -u LD_LIBRARY_PATH ./build/raw-slam/isaac_slam_from_raw \
  --raw-dir dataset/002/2026_1204/raw/test3 \
  --calib dataset/002/calib.yaml \
  --trajectory-frame both \
  --output-dir dataset/002/2026_1204/result/isaac_vslam
```

| 参数 | 作用 | 默认值 |
| --- | --- | --- |
| `--raw-dir DIRECTORY` | RAW 数据根目录 | 必填 |
| `--calib FILE` | 本次采集对应的 EGO 鱼眼相机及 IMU 标定 | 依次查找 RAW 目录及其父目录下的 `calib.yaml` |
| `--trajectory-frame cam0\|imu\|both` | 导出左相机、IMU 或两条轨迹 | `cam0` |
| `--output-dir DIRECTORY` | 轨迹输出目录 | 当前运行目录下的 `output/` |
| `--imu-time-offset-sec SECONDS` | 显式覆盖加到 IMU 时间戳上的修正量，范围 ±10 秒 | 取 `timeshift_cam_imu` 的相反数 |

成功时终端打印输出文件路径。运行日志给出输入数量、测得的 IMU 频率、时间覆盖不足的跳帧数、跟踪丢失数和导出位姿数。无有效 SLAM 位姿时，程序返回错误。

## RAW 数据与标定

- `images/` 存放左右水平拼接的图像，左半为 `cam0`，右半为 `cam1`。拼接图宽度为单目标定宽度的两倍，高度等于单目标定高度。
- 优先使用 `aligned/` 下完整的 `image_timestamps.txt` 和 `imu.csv`，其次查找 RAW 根目录下同名的文件对。两个文件均为带表头的 CSV，时间戳为严格递增的非负整数纳秒。
- `image_timestamps.txt` 使用 `image_file` 和 `cam_time_ns` 列。`image_file` 相对于 `images/`。
- `imu.csv` 使用 `time_ns`、`gyro_x_rad_s`、`gyro_y_rad_s`、`gyro_z_rad_s`、`acc_x_m_s2`、`acc_y_m_s2` 和 `acc_z_m_s2` 列。程序根据测量时间跨度计算 IMU 频率，按修正后的时间把 IMU 融合进双目跟踪。
- `cam0`、`cam1` 提供鱼眼内参、分辨率及 `T_cam_imu`。`T_cam_imu` 将点从 IMU 坐标系变换到对应相机坐标系。`cam1.T_cam1_cam0` 用于校验双目外参。标定平移单位为毫米。
- 两路 `timeshift_cam_imu` 以秒为单位，换算到纳秒后须一致。标定采用 `t_imu = t_cam + timeshift_cam_imu`，回放从 IMU 时间戳减去该偏移，把测量换到相机时间轴。`test3` 的默认修正量为 `-7168853 ns`。
- `imu` 提供 `scale-misalignment-no-gsens` 模型的零偏、内参、噪声密度和随机游走。`gyro_bias` 的单位为 rad/s，`accel_bias` 的单位为 m/s²。回放应用 `M_acc⁻¹(a - accel_bias)` 和 `(M_gyro · C_gyro_i)⁻¹(w - gyro_bias)`，该模型要求 `A_g_sensitivity` 为零。

## TUM 轨迹与坐标系

单独导出左相机或 IMU 时，文件名为 `output/<RAW目录名>_issaacvslam_<YYYYMMDD_HHMMSS>_trajectory.txt`。双输出时左相机沿用该名称，IMU 文件为 `output/<RAW目录名>_issaacvslam_<YYYYMMDD_HHMMSS>_imu_trajectory.txt`。文件名时间使用系统本地时间，同名文件会保留，重复运行可指定新的输出目录。

每行八列，依次为 `timestamp tx ty tz qx qy qz qw`。第一列来自 `cam_time_ns`，以秒和九位小数表示。平移单位为米，旋转使用单位四元数。

轨迹分别以对应传感器的首个有效 SLAM 位姿为原点和朝向，首行的位姿是 `0 0 0 0 0 0 1`。左相机使用光学坐标轴（右、下、前），IMU 使用标定给出的 IMU 轴向。使用 `both` 可以从同一次 SLAM 结果生成时间点一致的两条轨迹，便于核对传感器间的外参关系。
