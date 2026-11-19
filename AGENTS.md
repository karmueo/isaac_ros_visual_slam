<!-- 本文件说明 Isaac ROS Visual SLAM 仓库的构建、测试与贡献约定。 -->

# Repository Guidelines

## 项目结构

- `isaac_ros_cuvslam/` 包含 ROS 2 Visual SLAM 节点。C++ 代码位于 `src/` 和 `include/isaac_ros_cuvslam/`，传感器配置位于 `launch/` 和 `config/`，可视化资源位于 `rviz/` 和 `foxglove_layouts/`。
- `isaac_ros_visual_slam_interfaces/` 在 `msg/` 和 `srv/` 中定义 ROS 消息和服务。
- `cuvslam/` 是提供 CUDA SLAM 库的 Git 子模块。测试位于 `isaac_ros_cuvslam/test/`，由 Git LFS 管理的测试数据位于该包的 `test/test_cases/rosbags/`。

## 构建、测试与运行

使用已安装 ROS 2、CUDA 和所需依赖的 Isaac ROS 开发环境。将仓库放在工作空间的 `src/` 目录下。

- 在仓库根目录运行 `git submodule update --init --recursive` 获取 cuVSLAM，再运行 `git lfs pull` 下载 rosbag 测试数据。
- 在工作空间根目录运行 `colcon build --symlink-install --packages-up-to isaac_ros_cuvslam`，构建节点及其工作空间内的依赖。
- 启动或测试前，在工作空间根目录运行 `source install/setup.bash`。连接 RealSense 相机并安装 `realsense2_camera` 后，运行 `ros2 launch isaac_ros_cuvslam isaac_ros_visual_slam_realsense.launch.py`。
- 运行 `colcon test --packages-select isaac_ros_cuvslam isaac_ros_visual_slam_interfaces`，再用 `colcon test-result --verbose` 查看失败详情。

## 代码风格

遵循相邻代码的风格。C++ 使用两个空格缩进，类型名采用 `PascalCase`，成员变量名以下划线结尾，文件名和 ROS 参数名采用 `snake_case`。Python 使用四个空格缩进，函数名采用 `snake_case`。保留文件头的 SPDX 声明。两个包均在测试时通过 `ament_lint_auto` 运行 `ament_lint_common` 检查。

## 测试约定

C++ 单元测试使用 GoogleTest，可参考 `test_message_stream_sequencer.cpp`。集成测试使用 ROS 2 的 `launch_testing`。里程计冒烟测试按 `isaac_ros_visual_slam_pol_*.py` 命名，服务测试按 `isaac_ros_visual_slam_srv_*.py` 命名。在对应包的 `CMakeLists.txt` 中注册新增测试。仓库目前未配置覆盖率阈值。

## 提交与拉取请求

提交标题应简短，并以动词开头，例如 `Reduce image buffer size`。按 [CONTRIBUTING.md](CONTRIBUTING.md) 的要求，使用 `git commit -s` 为每次提交添加签署记录。拉取请求应概述行为变更，链接相关议题并附上验证结果。涉及传感器或可视化的变更时，注明用于验证的硬件或 rosbag。
