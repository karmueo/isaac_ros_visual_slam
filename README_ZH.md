<!-- 本文件是 Isaac ROS Visual SLAM 项目 README 的中文译文。 -->

# Isaac ROS Visual SLAM

基于双目视觉惯性里程计（SVIO）的同步定位与建图（SLAM），由 NVIDIA 加速。

<div align="center"><a class="reference internal image-reference" href="https://media.githubusercontent.com/media/NVIDIA-ISAAC-ROS/.github/release-5.1/resources/isaac_ros_docs/repositories_and_packages/isaac_ros_visual_slam/cuvslam_ros_3.gif/"><img alt="Isaac ROS Visual SLAM 演示" src="https://media.githubusercontent.com/media/NVIDIA-ISAAC-ROS/.github/release-5.1/resources/isaac_ros_docs/repositories_and_packages/isaac_ros_visual_slam/cuvslam_ros_3.gif/" width="800px"/></a></div>

---

## 网络研讨会

观看按需回放，了解如何使用此软件包。[在 Jetson 上使用 vSLAM 实现 250 FPS 的 ROS 2 精确定位](https://gateway.on24.com/wcc/experience/elitenvidiabrill/1407606/3998202/isaac-ros-webinar-series)

---

## 概览

Isaac ROS Visual SLAM 是一款性能领先的 ROS 2 视觉同步定位与建图（VSLAM）软件包。它使用一个或多个双目相机，并可选用惯性测量单元（IMU）来估计里程计，为导航提供输入。该软件包利用 GPU 加速，为机器人应用提供实时、低延迟的结果。VSLAM 可为地面移动机器人提供额外的里程计来源，也可作为无人机的主要里程计来源。

VSLAM 可以通过视觉估计机器人相对于起始位置的位置，这称为视觉里程计（VO）。在无法使用 GPS 的环境（例如室内），或 GPS 信号时断时续的环境（例如建筑物遮挡卫星视线的城市区域），这一方法尤其有用。该方法以多帧双目相机图像和 IMU 数据为输入。它在双目图像对中寻找匹配的关键点，并根据两个相机之间的基线估算关键点的距离。通过跟踪连续图像中的关键点运动，VSLAM 可估算相机的三维运动，进而计算里程计并输出给导航系统。与经典 VSLAM 方法相比，这种方法借助 GPU 加速实时检测和匹配更多关键点，并通过精细调优尽量减小整体重投影误差。

关键点来自图像中具有辨识度的特征，即使尺度、方向、视角、光照或图像噪声发生变化，这些特征也能被重复检测到。在某些情况下，图像中的关键点可能很少，甚至完全没有。例如，相机视野中只有一面大面积的纯色墙时，可能检测不到任何关键点。当关键点不足时，该模块会利用 IMU 测得的运动数据来估算里程计。这种方法称为视觉惯性里程计（VIO），能在场景缺少可供视觉跟踪的显著特征时改善估计效果。

SLAM（同步定位与建图）在 VIO 的基础上建立关键点地图，用于判断当前区域是否曾被观测过。当 VSLAM 识别出曾经观测过的区域时，会利用这一信息降低地图估计的不确定性，这称为回环闭合。VSLAM 采用计算效率更高的统计方法，能够实时处理回环闭合并改善其收敛表现。

<div align="center"><a class="reference internal image-reference" href="https://media.githubusercontent.com/media/NVIDIA-ISAAC-ROS/.github/release-5.1/resources/isaac_ros_docs/repositories_and_packages/isaac_ros_visual_slam/vslam_odometry_nav2_diagram.png/"><img alt="VSLAM 里程计与 Nav2 的关系示意图" src="https://media.githubusercontent.com/media/NVIDIA-ISAAC-ROS/.github/release-5.1/resources/isaac_ros_docs/repositories_and_packages/isaac_ros_visual_slam/vslam_odometry_nav2_diagram.png/" width="880px"/></a></div>

导航系统所需的里程计可以通过多种方法估计。各种方法都受传感器自身局限的影响。例如，黑色表面可能吸收激光雷达发出的光，导致回波缺失。车轮打滑时，轮编码器脉冲计数可能无法准确反映位移。场景缺少显著特征时，相机图像中可检测到的关键点也会减少。一种实用的方法是使用多个传感器，通过不同方式估计里程计，让不同方法相互弥补各自的系统性局限。当有三组独立的里程计估计时，可以检测其中一种方法的失效，并将多组估计融合为质量更高的结果。VSLAM 通过视觉和 IMU 估计里程计，可与常见的激光雷达里程计和轮式里程计搭配使用。还可以将多个双目相机朝向不同方向，同时获得多组视觉里程计估计，进一步提高观测的多样性。

有关 VSLAM 的更多信息，请参阅 [cuVSLAM SLAM](https://nvidia-isaac-ros.github.io/concepts/visual_slam/cuvslam/index.html) 文档。

## 精度

根据 KITTI [视觉里程计与 SLAM 评测（2012）](https://www.cvlibs.net/datasets/kitti/eval_odometry.php)，VSLAM 在面向实时应用的同类软件包中取得了最低的平移误差和旋转误差。

| 方法 | 运行时间 | 平移误差 | 旋转误差 | 平台 |
|------|----------|----------|----------|------|
| [VSLAM](https://nvidia-isaac-ros.github.io/concepts/visual_slam/cuvslam/index.html) | 0.007 秒 | 0.94% | 0.0019 度/米 | Jetson AGX Xavier `aarch64` |
| [ORB-SLAM2](https://github.com/raulmur/ORB_SLAM2) | 0.06 秒 | 1.15% | 0.0027 度/米 | 2 个核心，频率 >3.5 GHz，`x86_64` |

除了标准基准测试，我们还使用行程超过 1000 米的序列测试 VSLAM 的回环闭合，覆盖室内和室外场景。

## 文档

有关如何使用此仓库，请参阅 [Isaac ROS 文档](https://nvidia-isaac-ros.github.io/repositories_and_packages/isaac_ros_visual_slam/index.html)。

---

## 软件包

* [`isaac_ros_cuvslam`](https://nvidia-isaac-ros.github.io/repositories_and_packages/isaac_ros_visual_slam/isaac_ros_cuvslam/index.html)
  * [快速入门](https://nvidia-isaac-ros.github.io/repositories_and_packages/isaac_ros_visual_slam/isaac_ros_cuvslam/index.html#quickstart)
  * [尝试更多示例](https://nvidia-isaac-ros.github.io/repositories_and_packages/isaac_ros_visual_slam/isaac_ros_cuvslam/index.html#try-more-examples)
  * [坐标系](https://nvidia-isaac-ros.github.io/repositories_and_packages/isaac_ros_visual_slam/isaac_ros_cuvslam/index.html#coordinate-frames)
  * [故障排查](https://nvidia-isaac-ros.github.io/repositories_and_packages/isaac_ros_visual_slam/isaac_ros_cuvslam/index.html#troubleshooting)
  * [API](https://nvidia-isaac-ros.github.io/repositories_and_packages/isaac_ros_visual_slam/isaac_ros_cuvslam/index.html#api)
* [`isaac_ros_visual_slam_interfaces`](https://nvidia-isaac-ros.github.io/repositories_and_packages/isaac_ros_visual_slam/isaac_ros_visual_slam_interfaces/index.html)

## 最新动态

2026-11-16 更新：针对 Isaac ROS 5.1.0 版本进行了兼容性和集成更新。
