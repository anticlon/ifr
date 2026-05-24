# IFR ROS2 CV 工作空间

> NCUT DreamTeam IFR 实验室计算机视觉 ROS2 功能包集合

[![ROS2](https://img.shields.io/badge/ROS2-Foxy-blue.svg)](https://docs.ros.org/en/foxy/)
[![License](https://img.shields.io/badge/License-AGPLv3-green.svg)](LICENSE)

## 工作空间概览

本工作空间包含用于 RoboMaster 机器人竞赛视觉感知系统的 ROS2 功能包，提供相机驱动、图像处理、目标跟踪、系统监控等基础工具。

## 功能包分类

### 📡 接口定义

| 功能包名                                 | 用途                       | 关键接口                                                          |
| ---------------------------------------- | -------------------------- | ----------------------------------------------------------------- |
| [ifr_interface](./ifr_interface)         | 自定义消息/服务/动作定义   | `BayerImage`, `CpuWatcherInfo`, `TimeWatcherRecord`, `ThreadInfo` |
| [ros_foxglove_msgs](./ros_foxglove_msgs) | Foxglove Studio 可视化消息 | `CompressedVideo`, `ImageMarkerArray`                             |

### 📷 相机驱动

| 功能包名                           | 用途             | 支持硬件                       | 特殊功能                      |
| ---------------------------------- | ---------------- | ------------------------------ | ----------------------------- |
| [daheng_camera](./daheng_camera)   | 大恒工业相机驱动 | 大恒 MER/GX 系列               | 零拷贝 Bayer 输出、多相机     |
| [haikang_camera](./haikang_camera) | 海康工业相机驱动 | 海康 MV 系列                   | 零拷贝 Bayer 输出、自动白平衡 |
| [fake_camera](./fake_camera)       | 视频文件仿真     | 视频文件 (H.264/H.265/VP9/AV1) | 压缩视频流输出                |

### 🛠️ 工具库

| 功能包名                       | 用途                            | 核心组件                                     |
| ------------------------------ | ------------------------------- | -------------------------------------------- |
| [ifr_common](./ifr_common)     | 公共工具、宏定义、CUDA 内存管理 | `MemMapPool`, `IFR_ASSERT`, `IFR_CLS_NMNC_P` |
| [camera_tools](./camera_tools) | 相机数据处理工具                | `RawIO` 类                                   |
| [img_saver](./img_saver)       | 图像采集保存工具                | `ImageSaver` 节点                            |

### 📊 监控调试

| 功能包名                       | 用途         | 监控维度                |
| ------------------------------ | ------------ | ----------------------- |
| [ifr_watcher](./ifr_watcher)   | 系统性能监控 | CPU 使用率、线程信息    |
| [time_watcher](./time_watcher) | 处理时间分析 | 端到端延迟、各阶段耗时  |
| [fake_lidar](./fake_lidar)     | 仿真定位     | 基于 cmd_vel 的位姿估计 |

### 🧮 算法库

| 功能包名                                   | 用途       | 算法                                       |
| ------------------------------------------ | ---------- | ------------------------------------------ |
| [ifr_algorithm_sort](./ifr_algorithm_sort) | 多目标跟踪 | SORT (Simple Online and Realtime Tracking) |

### 🌐 Web 接口

| 功能包名                     | 用途         | 状态      |
| ---------------------------- | ------------ | --------- |
| [ifr_web_api](./ifr_web_api) | Web API 接口 | 🚧 开发中 |

## 构建说明

### 系统依赖

1. ROS2 (Foxy)
2. 大恒SDK: 从官网下载 GalaxySDK 并安装
3. 海康SDK: 安装 MVS 到 /opt/MVS
4. FFmpeg: 用于 fake_camera
5. OpenCV: 用于相机数据处理

### 构建命令

```bash
# 构建
./build.bash

# 仅构建特定包
./src/build.bash --pselect daheng_camera
```
