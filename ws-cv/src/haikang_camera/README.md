# haikang_camera

> 海康工业相机 ROS2 驱动节点

## 用途

本功能包提供海康威视 (Hikrobot/Hikvision) 工业相机的 ROS2 驱动，支持通过 MVS SDK 访问相机硬件，发布 Bayer 格式图像（零拷贝）和标准 ROS 图像消息。

## 节点

### HikCameraNode

海康相机驱动节点。

```bash
ros2 run haikang_camera haikang_camera_node
```

## 接口

### 发布的话题

| 话题名                     | 消息类型                       | 描述                        | QoS        |
| -------------------------- | ------------------------------ | --------------------------- | ---------- |
| `/camera/image_raw`        | `sensor_msgs/msg/Image`        | 标准 RGB 图像 (RGB8 编码)   | SensorData |
| `/image_bayer/image`       | `ifr_interface/msg/BayerImage` | Bayer 格式图像 (零拷贝指针) | BestEffort |
| `/image_bayer/camera_info` | `sensor_msgs/msg/CameraInfo`   | 相机参数                    | 持久化     |

### 订阅的话题

| 话题名                    | 消息类型                      | 描述               |
| ------------------------- | ----------------------------- | ------------------ |
| `/image_bayer/return_ptr` | `ifr_interface/msg/CommonPtr` | Bayer 图像指针返还 |

### 参数

#### 相机基础参数

| 参数名                | 类型     | 默认值                                               | 描述                    |
| --------------------- | -------- | ---------------------------------------------------- | ----------------------- |
| `camera_name`         | `string` | `"hki_camera"`                                       | 相机名称标识            |
| `camera_info_url`     | `string` | `"package://haikang_camera/config/camera_info.yaml"` | 相机标定文件 URL        |
| `use_sensor_data_qos` | `bool`   | `true`                                               | 是否使用 SensorData QoS |

#### 曝光参数

| 参数名          | 类型     | 默认值   | 描述           |
| --------------- | -------- | -------- | -------------- |
| `exposure_time` | `double` | `5000.0` | 曝光时间 (ns)  |
| `fps`           | `double` | `100.0`  | 采集帧率 (fps) |

#### 增益参数

| 参数名          | 类型     | 默认值   | 描述                      |
| --------------- | -------- | -------- | ------------------------- |
| `analog_gain`   | `double` | `10.0`   | 模拟增益                  |
| `autobalance`   | `bool`   | `true`   | 自动白平衡                |
| `rgb_balance.r` | `double` | `1000.0` | 红色通道增益 (手动时生效) |
| `rgb_balance.g` | `double` | `1000.0` | 绿色通道增益 (手动时生效) |
| `rgb_balance.b` | `double` | `1000.0` | 蓝色通道增益 (手动时生效) |

## 核心原则

### 1. 双输出模式

与大恒相机驱动类似，同时提供标准 ROS 图像和零拷贝 Bayer 图像：

```
┌─────────────────┐
│  Hikrobot MVS   │
│    SDK          │
└────────┬────────┘
         │
    ┌────┴────┐
    ▼         ▼
┌────────┐  ┌──────────────┐
│  Bayer │  │    Bayer     │
│→RGB(降 │  │  Zero-Copy   │
│  采样) │  │   Pointer    │
│        │  │              │
│/camera │  │/image_bayer  │
│/image  │  │/image        │
└────────┘  └──────────────┘
```

### 2. 降采样 RGB 输出

为避免 USB 带宽瓶颈，RGB 图像采用**降采样策略**：

- Bayer 图像：全分辨率、全帧率发布
- RGB 图像：500ms 间隔采样发布（用于调试和监控）

### 3. 自动白平衡

支持自动和手动白平衡模式：

```cpp
// 自动模式 (默认)
MV_CC_SetEnumValue(camera_handle_, "BalanceWhiteAuto", MV_BALANCEWHITE_AUTO_CONTINUOUS);

// 手动模式 (通过参数设置关闭 autobalance 后)
MV_CC_SetEnumValue(camera_handle_, "BalanceWhiteAuto", MV_BALANCEWHITE_AUTO_OFF);
// 然后分别设置 r/g/b 增益
```

### 4. 智能采集策略

```cpp
// 设置图像缓存节点数
MV_CC_SetImageNodeNum(camera_handle_, 100);

// 使用最新图像策略 (避免处理延迟)
MV_CC_SetGrabStrategy(camera_handle_, MV_GrabStrategy_LatestImages);
```

## 使用示例

### 基本启动

```bash
ros2 run haikang_camera haikang_camera_node
```

### 带参数启动

```bash
ros2 run haikang_camera haikang_camera_node --ros-args \
    -p camera_name:="armor_cam" \
    -p fps:=120.0 \
    -p exposure_time:=3000.0 \
    -p analog_gain:=8.0 \
    -p autobalance:=true
```

### Launch 文件示例

```python
# launch/haikang_camera.launch.py
from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    return LaunchDescription([
        Node(
            package='haikang_camera',
            executable='haikang_camera_node',
            name='haikang_camera',
            parameters=[{
                'camera_name': 'armor_camera',
                'fps': 100.0,
                'exposure_time': 5000.0,
                'analog_gain': 10.0,
                'autobalance': True,
                'camera_info_url': 'package://haikang_camera/config/camera_info.yaml'
            }]
        )
    ])
```

### 手动白平衡配置

```python
# 关闭自动白平衡，手动设置 RGB 增益
parameters=[{
    'autobalance': False,
    'rgb_balance.r': 1200.0,
    'rgb_balance.g': 1000.0,
    'rgb_balance.b': 1100.0
}]
```

## 相机标定

标定文件格式与大恒相机兼容，存放于 `config/` 目录。

## 依赖项

- ROS2 Humble
- MVS SDK (海康机器人机器视觉软件)
  - 默认安装路径: `/opt/MVS`
  - 需要链接 `libMvCameraControl.so`
- OpenCV
- `ifr_interface`, `ifr_watcher`

## 系统要求

### Linux 安装

1. 从海康机器人官网下载 MVS Linux 版本
2. 解压并运行安装脚本
3. 确保 `/opt/MVS/lib/64/libMvCameraControl.so` 存在

### 权限配置

```bash
# 添加用户到 video 组（USB 相机）
sudo usermod -a -G video $USER

# 或配置 udev 规则（推荐用于生产环境）
# 参考 MVS 安装包中的 udev 配置
```

## 与大恒相机的区别

| 特性     | 大恒相机      | 海康相机            |
| -------- | ------------- | ------------------- |
| SDK      | Galaxy SDK    | MVS SDK             |
| 触发模式 | 支持软/硬触发 | 支持软/硬触发       |
| RGB 输出 | 全帧率        | 降采样 (2Hz)        |
| 白平衡   | SDK 自动      | 支持自动/手动       |
| 缓存策略 | 固定缓存      | 可配置 LatestImages |

## 故障排除

| 问题         | 可能原因         | 解决方案                                    |
| ------------ | ---------------- | ------------------------------------------- |
| 枚举不到相机 | MVS 未安装       | 检查 `/opt/MVS` 是否存在                    |
| 打开相机失败 | 权限不足         | 检查用户是否在 video 组                     |
| 图像偏色     | 白平衡未正确设置 | 调整 `autobalance` 或手动 RGB 增益          |
| RGB 画面卡顿 | 正常现象         | RGB 为降采样输出，使用 Bayer 流进行实时处理 |
| 采集失败     | 带宽不足         | 降低分辨率或使用 GigE 相机                  |
