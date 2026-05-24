# rm_buff

[![License: AGPL v3](https://img.shields.io/badge/License-AGPL%20v3-blue.svg)](https://www.gnu.org/licenses/agpl-3.0)
[![ROS2](https://img.shields.io/badge/ROS2-Humble-green.svg)](https://docs.ros.org/en/humble/)
[![OpenCV](https://img.shields.io/badge/OpenCV-4.x-orange.svg)](https://opencv.org/)

**华南虎战队神符（能量机关）识别ROS2节点 (Buff/Rune Detector for RoboMaster)**

---

## 🔍 调试面板速查 (Foxglove)

本节点在调试模式下通过多种可视化方式输出内部状态。在 Foxglove Studio 中，根据数据类型选择对应的面板类型，以获得最佳可视化效果：

| 可视化方式 | Topic 名称 | 消息类型 | 推荐面板 | 发布条件 | 说明 |
| :--- | :--- | :--- | :--- | :--- | :--- |
| **原始信号 / 数值表** | `/rm_buff/debug/diagnostics` | `rm_interface/RuneDiagnostics` | **Raw Messages / Plot** | 始终发布（100ms 节流） | 完整诊断数据：检测状态、PnP 质量、角速度、掉帧计数、拒绝原因列表等。适合用 Plot 面板追踪 `angle_speed`、`vanish_count` 等时序曲线 |
| **原始信号 / 数值表** | `/rm/buff/predictData` | `rm_interface/BuffData` | **Raw Messages** | 始终发布 | 精简控制输出：只有 `has_target`、`pose`、`angle`、`valid_pnp` 5 个字段。用于验证下游接收到的原始控制信号 |
| **图像 Overlay** | `/rm_buff/debug/annotations` | `foxglove_msgs/ImageAnnotations` | **Image** (Annotations) | `debug_show=true` | 2D 图像标注：黄色=中心R，红色=激活靶心，绿色=激活扇叶，青色=未激活扇叶。直接在图像上叠加几何图形 |
| **图像 Overlay** | `/rm_buff/debug/raw_detections` | `foxglove_msgs/ImageAnnotations` | **Image** (Annotations) | `debug_show=true` | 原始检测结果标注：显示 detector 层级（未经过滤波器）检测到的所有候选特征，用于排查误检/漏检 |
| **图像** | `/rm_buff/debug/image/detected` | `sensor_msgs/Image` | **Image** | `debug_show=true` | 渲染了所有检测框和标签的可视化图像，适合保存截图或录屏 |
| **图像** | `/rm_buff/debug/image/binary` | `sensor_msgs/Image` | **Image** | `debug_show=true` | 颜色分割后的二值图像，用于排查光照和颜色阈值问题 |
| **3D Marker** | `/rm_buff/debug/markers` | `visualization_msgs/MarkerArray` | **3D** | `debug_show=true` | 3D 空间可视化：红色球体 = 陀螺仪系估计的 R 中心位置；绿色箭头 = 相机系下当前神符位姿（含朝向）。需要配置 TF 或固定 frame 为 `camera_link` / `odom` |

> **使用建议**：
> - **排查算法问题**：先看 `diagnostics.rejection_reasons`（人类可读拒绝原因），再看 `raw_detections` vs `annotations` 的差异（滤波器是否过滤了正确目标）
> - **调 PnP / 坐标系**：开 3D 面板看 `/rm_buff/debug/markers`，对比红色球体（中心估计）和绿色箭头（检测位姿）的空间关系是否合理
> - **调颜色阈值**：开 Image 面板看 `/rm_buff/debug/image/binary`，确保 R 标和扇叶在二值图中完整且噪声少

---

## 📋 目录

- [功能概述](#功能概述)
- [系统架构](#系统架构)
- [接口定义](#接口定义)
  - [订阅的话题](#订阅的话题)
  - [发布的话题](#发布的话题)
  - [参数](#参数)
- [核心组件](#核心组件)
- [使用方法](#使用方法)
- [调试图像标注](#调试图像标注)
- [配置文件](#配置文件)
- [依赖项](#依赖项)
- [aim_type协作说明](#aim_type协作说明)
- [算法原理](#算法原理)

---

## 功能概述

`rm_buff` 是专为RoboMaster比赛设计的神符识别模块，主要功能包括：

- **实时图像处理**：接收相机图像流，进行颜色分割和二值化处理
- **特征提取与匹配**：识别神符的扇叶、靶心和中心点等关键特征
- **PnP位姿解算**：通过3D-2D对应点计算神符在相机坐标系中的位姿
- **多帧追踪**：使用卡尔曼滤波器对目标进行稳定追踪和预测
- **陀螺仪融合**：结合IMU数据实现坐标系变换和位姿补偿

### 系统角色

在完整的RoboMaster视觉系统中，`rm_buff` 负责：

1. 接收来自相机的图像和相机参数
2. 接收来自IMU的陀螺仪数据用于姿态补偿
3. 输出检测到的神符目标位姿给追踪器（tracker）

---

## 系统架构

```
┌─────────────────────────────────────────────────────────────────┐
│                        rm_buff_node                             │
├─────────────────────────────────────────────────────────────────┤
│  ┌──────────────┐  ┌──────────────┐  ┌──────────────────────┐   │
│  │ Image Sub    │  │ Camera Info  │  │ IMU Sub              │   │
│  │ /camera/...  │  │ /camera/...  │  │ /imu/data            │   │
│  └──────┬───────┘  └──────┬───────┘  └──────────┬───────────┘   │
│         │                 │                     │               │
│         └─────────────────┴─────────────────────┘               │
│                           │                                     │
│                    ┌──────▼──────┐                              │
│                    │  cv::Mat    │                              │
│                    │  GyroData   │                              │
│                    └──────┬──────┘                              │
│                           │                                     │
│              ┌────────────▼────────────┐                        │
│              │     RuneDetector        │                        │
│              │  - binary()             │                        │
│              │  - findFeatures()       │                        │
│              │  - extractRuneFeatures()│                        │
│              │  - getPnpData()         │                        │
│              └────────────┬────────────┘                        │
│                           │                                     │
│              ┌────────────▼────────────┐                        │
│              │      RuneGroup          │                        │
│              │  - Tracking & Filtering │                        │
│              │  - EKF Prediction       │                        │
│              └────────────┬────────────┘                        │
│                           │                                     │
│              ┌────────────▼────────────┐                        │
│              │    extractTarget()      │                        │
│              └────────────┬────────────┘                        │
│                           │                                     │
│  ┌────────────────────────▼────────────────────────┐            │
│  │     Buff Data Publisher                         │            │
│  │  /rm/buff/predictData (rm_interface/BuffData)   │            │
│  └─────────────────────────────────────────────────┘            │
│                                                                 │
│  ┌─────────────────────────────────────────────────┐            │
│  │     Debug Publishers (optional)                 │            │
│  │     /rm_buff/debug/image/binary                 │            │
│  │     /rm_buff/debug/image/detected               │            │
│  └─────────────────────────────────────────────────┘            │
└─────────────────────────────────────────────────────────────────┘
```

---

## 接口定义

### 订阅的话题

| 话题名                | 消息类型                     | QoS           | 描述                                    |
| --------------------- | ---------------------------- | ------------- | --------------------------------------- |
| `/camera/image_raw`   | `sensor_msgs/msg/Image`      | SensorDataQoS | 相机图像输入，支持 bgr8/rgb8/mono8 编码 |
| `/camera/camera_info` | `sensor_msgs/msg/CameraInfo` | SensorDataQoS | 相机内参和畸变系数                      |
| `/imu/data`           | `sensor_msgs/msg/Imu`        | SensorDataQoS | IMU数据，用于获取姿态和角速度           |

### 发布的话题

| 话题名 | 消息类型 | QoS | 描述 | 频率 | 发布条件 |
| :--- | :--- | :--- | :--- | :--- | :--- |
| `/rm/buff/predictData` | `rm_interface/BuffData` | SensorDataQoS | **控制输出**：精简的神符目标位姿和角度，供 `rm_serial_port` 消费 | 与输入图像同步 | 始终 |
| `/rm_buff/debug/diagnostics` | `rm_interface/RuneDiagnostics` | SensorDataQoS | **诊断面板**：完整检测状态、PnP质量、角速度、掉帧计数、拒绝原因列表 | 受 `diagnostics_interval_ms` 控制，默认 100ms | 始终 |
| `/rm_buff/debug/image/binary` | `sensor_msgs/Image` | 默认 | 颜色分割后的二值图像 | 受 `debug_image_interval_ms` 控制，默认 500ms | `debug_show=true` |
| `/rm_buff/debug/image/detected` | `sensor_msgs/Image` | 默认 | 检测结果可视化图像（含检测框和标签） | 受 `debug_image_interval_ms` 控制，默认 500ms | `debug_show=true` |
| `/rm_buff/debug/annotations` | `foxglove_msgs/ImageAnnotations` | 默认 | **2D 图像标注**：中心R(黄)、激活靶心(红)、激活扇叶(绿)、未激活扇叶(青) | 受 `debug_image_interval_ms` 控制 | `debug_show=true` |
| `/rm_buff/debug/raw_detections` | `foxglove_msgs/ImageAnnotations` | 默认 | **原始 2D 标注**：detector 层级未滤波的所有候选特征 | 受 `debug_image_interval_ms` 控制 | `debug_show=true` |
| `/rm_buff/debug/markers` | `visualization_msgs/MarkerArray` | 默认 | **3D 空间标注**：红色球体 = 陀螺仪系 R 中心估计；绿色箭头 = 相机系当前位姿 | 受 `diagnostics_interval_ms` 控制 | `debug_show=true` |

### 参数

| 参数名 | 类型 | 默认值 | 描述 |
| :--- | :--- | :--- | :--- |
| `color_thresh` | `int` | `160` | 颜色阈值，用于二值化分割 (0-255) |
| `debug_show` | `bool` | `false` | 是否启用调试图像和标注发布 |
| `debug_image_interval_ms` | `int` | `500` | 调试图像发送间隔（毫秒） |
| `diagnostics_interval_ms` | `int` | `100` | 诊断信息和 3D Marker 发送间隔（毫秒） |

---

## 核心组件

### 1. RuneBuffNode (ROS2节点)

**文件**: `src/rm_buff_node.cpp`

主节点类，继承自 `rclcpp::Node`，实现了：

- 参数声明与管理
- 话题订阅与发布
- 主处理循环调度
- 调试图像发布

### 2. RuneDetector (神符检测器)

**文件**: `include/rm_buff/detector/rune_detector.h`

核心检测算法类，主要方法：

| 方法                    | 功能描述                         |
| ----------------------- | -------------------------------- |
| `detect()`              | 主检测函数，输入图像输出检测结果 |
| `binary()`              | 图像二值化处理                   |
| `findFeatures()`        | 查找神符特征（扇叶、靶心、中心） |
| `extractRuneFeatures()` | 提取所有神符特征元素             |
| `getPnpData()`          | PnP位姿解算                      |
| `getRunes()`            | 构建神符组合体                   |
| `match()`               | 特征匹配与追踪关联               |

### 3. RuneGroup (神符组)

**文件**: `include/rm_buff/feature/rune_group.h`

神符组合追踪类，功能包括：

- 多帧数据关联
- EKF滤波器位姿估计
- 靶心切换检测
- 坐标系变换（相机↔陀螺仪）

### 4. 特征节点层次结构

```
FeatureNode (基类)
├── RuneTarget (靶心基类)
│   ├── RuneTargetInactive (未激活靶心)
│   └── RuneTargetActive (激活靶心)
├── RuneFan (扇叶基类)
│   ├── RuneFanInactive (未激活扇叶)
│   ├── RuneFanActive (激活扇叶)
│   └── RuneFanHump (扇叶凸起特征)
│       ├── TopHump
│       ├── BottomCenterHump
│       └── SideHump
├── RuneCenter (神符中心)
├── RuneCombo (神符组合体)
└── RuneGroup (神符序列组) ← TrackingFeatureNode
```

### 5. 滤波器

**文件**: `include/rm_buff/feature/rune_filter_ekf.h`, `rune_filter_fusion.h`

- **RuneFilterEKF_CV**: 扩展卡尔曼滤波器，基于恒定速度模型
- **RuneFilterFusion**: 多传感器数据融合策略

---

## 使用方法

### 1. 启动节点

```bash
# 使用默认参数启动
ros2 launch rm_buff rm_buff.launch.py

# 启用调试模式，识别蓝色目标
ros2 launch rm_buff rm_buff.launch.py debug_show:=true

# 使用独立节点模式（非组件化）
ros2 launch rm_buff rm_buff.launch.py use_composition:=false
```

### 2. 启动参数

| 参数                | 默认值                | 说明                     |
| ------------------- | --------------------- | ------------------------ |
| `debug_show`        | `false`               | 启用调试图像             |
| `target_color`      | `0`                   | 目标颜色 (0=RED, 1=BLUE) |
| `color_thresh`      | `160`                 | 颜色阈值                 |
| `image_topic`       | `/camera/image_raw`   | 输入图像话题             |
| `camera_info_topic` | `/camera/camera_info` | 相机信息话题             |
| `imu_topic`         | `/imu/data`           | IMU数据话题              |
| `target_topic`      | `/rm/buff/predictData` | 输出能量机关目标话题     |
| `use_composition`   | `true`                | 使用组件化模式           |

### 3. 使用 YAML 参数文件

```bash
ros2 run rm_buff rm_buff_component_node --ros-args --params-file /path/to/rm_buff_params.yaml
```

### 4. 查看调试输出

```bash
# 查看二值化图像
ros2 run image_view image_view --ros-args -r image:=/rm_buff/debug/image/binary

# 查看检测结果
ros2 run image_view image_view --ros-args -r image:=/rm_buff/debug/image/detected
```

---

## 调试图像标注

当启用调试模式 (`debug_show=true`) 时，节点会发布Foxglove格式的图像标注消息，可在Foxglove Studio中查看。

### 使用Foxglove Studio查看标注

1. 启动Foxglove Studio并连接到ROS2
2. 添加"Image"面板，订阅图像话题（如`/rm_buff/debug/image/detected`）
3. 在Image面板的"Annotations"设置中，添加`/rm_buff/debug/annotations`话题

### 标注颜色和含义

| 颜色     | 形状     | 含义         |
| -------- | -------- | ------------ |
| 黄色     | 圆形     | 中心R        |
| 红色     | 多边形   | 激活标靶     |
| 蓝色     | 多边形   | 未激活标靶   |
| 绿色     | 多边形   | 激活扇叶     |
| 青色     | 多边形   | 未激活扇叶   |
| 白色     | 文本     | 检测统计信息 |

---

## 配置文件

### 参数文件: `config/rm_buff_params.yaml`

```yaml
/**:
  ros__parameters:
    # 颜色阈值 (0-255)
    color_thresh: 160

    # 调试显示开关
    debug_show: false

    # 调试图像发送间隔（毫秒）
    debug_image_interval_ms: 500

    # 诊断信息发布间隔（毫秒）
    diagnostics_interval_ms: 100
```

### 检测器参数文件

检测器内部参数通过YML文件管理，位于 `src/detector/yml/` 目录：

- `RuneDetectorParam.yml`: 检测器全局参数
- `RuneCenterParam.yml`: 中心点检测参数
- `RuneFanParam.yml`: 扇叶检测参数
- `RuneTargetParam.yml`: 靶心检测参数
- `RuneTrackerParam.yml`: 追踪器参数
- `RuneGroupParam.yml`: 序列组参数
- `RuneFilterEKFParam.yml`: EKF滤波器参数

---

## 依赖项

### ROS2 依赖

| 包名 | 用途 |
| :--- | :--- |
| `rclcpp` | ROS2 C++客户端库 |
| `rclcpp_components` | 组件化节点支持 |
| `sensor_msgs` | 图像、相机信息、IMU消息 |
| `geometry_msgs` | 几何消息类型 |
| `std_msgs` | 标准消息类型 |
| `cv_bridge` | OpenCV-ROS图像转换 |
| `image_transport` | 图像传输优化 |
| `launch_ros` | Launch文件支持 |
| `foxglove_msgs` | Foxglove 2D 图像标注消息 |
| `visualization_msgs` | 3D Marker 可视化消息 |

### 项目依赖

| 包名 | 用途 |
| :--- | :--- |
| `rm_interface` | 自定义消息类型 (`BuffData`, `RuneDiagnostics`) |
| `rm_common` | 通用工具和类型定义 |
| `ifr_interface` | IFR接口定义 |

### 系统依赖

| 库名         | 最低版本 | 用途                 |
| ------------ | -------- | -------------------- |
| OpenCV       | 4.x      | 图像处理和计算机视觉 |
| CMake        | 3.5+     | 构建系统             |
| C++ Standard | C++17    | 语言标准             |

---

## aim_type协作说明

`rm_buff`节点与`rm_armor_finder`节点通过`/rm/aim_type`话题协调图像处理，实现装甲板和神符识别的互斥处理。

### 工作模式

| aim_type值 | 行为描述                                           |
| ----------- | -------------------------------------------------- |
| `0`         | 只有`rm_armor_finder`处理图像，`rm_buff`跳过处理    |
| `1`         | 只有`rm_buff`处理图像，`rm_armor_finder`跳过处理    |

### 同步机制

两个节点通过订阅`/rm/aim_type`话题实时同步当前目标类型，确保：
- 避免两个节点同时处理图像造成的资源浪费
- 根据操作员选择的打击目标类型自动切换识别模块
- 在装甲板模式和神符模式间无缝切换

---

## 算法原理

### 1. 图像预处理

1. **颜色分割**: 根据目标颜色（红/蓝）进行阈值分割
2. **二值化**: 生成二值图像用于轮廓提取
3. **轮廓检测**: 使用OpenCV findContours提取轮廓

### 2. 特征提取

从轮廓中提取以下特征：

- **未激活靶心** (Inactive Target): 5个待击打的目标
- **激活靶心** (Active Target): 当前高亮的目标
- **未激活扇叶** (Inactive Fan): 5个未激活的扇叶
- **激活扇叶** (Active Fan): 当前旋转的扇叶
- **神符中心** (Center): 旋转中心点

### 3. 特征匹配

1. 计算旋转中心
2. 根据几何关系匹配靶心-中心-扇叶三元组
3. 与上一帧追踪器进行数据关联

### 4. PnP解算

使用OpenCV的solvePnP函数，基于：

- 3D模型点（神符物理尺寸）
- 2D图像点（检测到的特征角点）
- 相机内参和畸变系数

输出：相机坐标系下的旋转和平移向量

### 5. 追踪与滤波

1. **卡尔曼滤波**: 对位姿进行平滑处理
2. **坐标变换**: 相机坐标系 ↔ 陀螺仪坐标系
3. **预测**: 基于旋转模型预测未来位置

---

## 文件结构

```
rm_buff/
├── CMakeLists.txt              # 构建配置
├── package.xml                 # 包元数据
├── README.md                   # 本文件
├── config/
│   └── rm_buff_params.yaml     # ROS2参数配置
├── include/
│   └── rm_buff/
│       ├── camera/             # 相机参数
│       ├── contour_proc/       # 轮廓处理
│       ├── core/               # 核心工具类
│       ├── dataio/             # 数据IO
│       ├── detector/           # 检测器
│       ├── feature/            # 特征类
│       └── math/               # 数学工具
├── launch/
│   └── rm_buff.launch.py       # 启动文件
└── src/
    ├── rm_buff_node.cpp        # 主节点
    ├── core/                   # 核心实现
    ├── detector/               # 检测器实现
    │   └── yml/                # 检测器参数
    ├── feature/                # 特征实现
    │   ├── rune_center/
    │   ├── rune_combo/
    │   ├── rune_fan/
    │   ├── rune_group/
    │   ├── rune_target/
    │   └── rune_tracker/
    └── math/                   # 数学实现
```

---

## 维护信息

- **维护者**: SCUT SouthChinaTiger
- **邮箱**: scut_southchinatiger@example.com
- **许可证**: AGPLv3
- **版本**: 0.0.1

---

## 参考

- [华南虎战队 algo_rm_buff 算法库](https://github.com/scut-southchinatiger)
- [RoboMaster 比赛规则](https://www.robomaster.com/)
- [ROS2 Humble 文档](https://docs.ros.org/en/humble/)
- [OpenCV 文档](https://docs.opencv.org/)
