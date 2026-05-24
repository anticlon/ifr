# daheng_camera

> 大恒工业相机 ROS2 驱动节点

## 用途

本功能包提供大恒 (Daheng Imaging) 工业相机的 ROS2 驱动，支持单相机和多相机配置。支持通过 Galaxy SDK 访问相机硬件，发布 Bayer 格式图像（零拷贝）和标准 ROS 图像消息。

## 节点

### CameraNode

单相机驱动节点。

```bash
ros2 run daheng_camera daheng_camera_node
```

### MultiCameraNode

多相机驱动节点，支持同时管理多个大恒相机。

```bash
ros2 run daheng_camera daheng_camera_multi
```

### ListCamera

列出可用相机节点（辅助工具）。

```bash
ros2 run daheng_camera daheng_camera_list
```

## 接口

### 发布的话题

| 话题名                     | 消息类型                       | 描述                        | QoS        |
| -------------------------- | ------------------------------ | --------------------------- | ---------- |
| `/camera/image_raw`        | `sensor_msgs/msg/Image`        | 标准 RGB 图像 (sensor_data) | SensorData |
| `/image_bayer/image`       | `ifr_interface/msg/BayerImage` | Bayer 格式图像 (零拷贝指针) | BestEffort |
| `/camera/camera_info`      | `sensor_msgs/msg/CameraInfo`   | 相机参数 (标准)             | SensorData |
| `/image_bayer/camera_info` | `sensor_msgs/msg/CameraInfo`   | 相机参数 (Bayer 流)         | SensorData |

### 订阅的话题

| 话题名                    | 消息类型                      | 描述               |
| ------------------------- | ----------------------------- | ------------------ |
| `/image_bayer/return_ptr` | `ifr_interface/msg/CommonPtr` | Bayer 图像指针返还 |

### 服务

| 服务名                   | 服务类型                           | 描述         |
| ------------------------ | ---------------------------------- | ------------ |
| `/camera/set_parameters` | `rcl_interfaces/srv/SetParameters` | 动态参数设置 |

### 参数

#### 相机基础参数

| 参数名            | 类型     | 默认值                   | 描述             |
| ----------------- | -------- | ------------------------ | ---------------- |
| `camera_name`     | `string` | `"dxi_camera"`           | 相机名称标识     |
| `frame_id`        | `string` | `"camera_optical_frame"` | 坐标系名称       |
| `camera_info_url` | `string` | `""`                     | 相机标定文件 URL |
| `flip`            | `bool`   | `false`                  | 是否翻转图像     |

#### 图像格式参数

| 参数名        | 类型   | 默认值  | 描述                                                   |
| ------------- | ------ | ------- | ------------------------------------------------------ |
| `cvtype`      | `int`  | -       | Bayer 转换算法 (0=NEIGHBOUR, 1=ADAPTIVE, 2=NEIGHBOUR3) |
| `use_trigger` | `bool` | `false` | 是否使用外触发模式                                     |

#### 曝光与增益参数

| 参数名          | 类型    | 描述                              |
| --------------- | ------- | --------------------------------- |
| `exposure_time` | `float` | 曝光时间 (ns)，自动从相机读取范围 |
| `analog_gain`   | `float` | 模拟增益，自动从相机读取范围      |

#### 帧率参数

| 参数名 | 类型     | 默认值 | 描述                     |
| ------ | -------- | ------ | ------------------------ |
| `fps`  | `double` | -      | 帧率 (Hz)，≤0 表示不控制 |

#### 多相机参数 (MultiCameraNode)

| 参数名       | 类型       | 默认值               | 描述           |
| ------------ | ---------- | -------------------- | -------------- |
| `open_type`  | `string[]` | `["index", "index"]` | 相机打开方式   |
| `cameras`    | `string[]` | `["1", "2"]`         | 相机标识列表   |
| `namespaces` | `string[]` | `["/cam1", "/cam2"]` | 各相机话题前缀 |

支持的 `open_type` 值:

- `index` / `idx`: 按索引打开
- `sn`: 按序列号打开
- `ip`: 按 IP 地址打开
- `mac`: 按 MAC 地址打开
- `userid`: 按用户 ID 打开

## 核心原则

### 1. 双输出模式

节点同时提供两种图像输出：

- **标准 ROS 图像**: `/camera/image_raw`，兼容所有 ROS 视觉工具
- **零拷贝 Bayer**: `/image_bayer/image`，用于高性能进程内处理

```
┌─────────────────┐
│  Daheng Camera  │
│    SDK (Galaxy) │
└────────┬────────┘
         │
    ┌────┴────┐
    ▼         ▼
┌────────┐  ┌──────────────┐
│  Bayer │  │    Bayer     │
│  → RGB │  │  Zero-Copy   │
│        │  │   Pointer    │
│/camera │  │/image_bayer  │
│/image  │  │/image        │
└────────┘  └──────────────┘
```

### 2. 智能指针管理

Bayer 图像使用引用计数内存管理：

1. 发布时增加引用计数
2. 消费者通过 `camera_tools::RawIO` 处理图像
3. 处理完成后返还指针，减少引用计数
4. 引用归零时，SDK 自动释放缓冲区

### 3. 动态参数调优

支持运行时调整相机参数，所有参数自动映射到相机 SDK 的对应功能：

```bash
# 动态设置曝光时间
ros2 param set /DahengCamera exposure_time 5000.0

# 动态设置增益
ros2 param set /DahengCamera analog_gain 10.0

# 动态设置帧率
ros2 param set /DahengCamera fps 100.0
```

### 4. 多相机同步

`MultiCameraNode` 支持同时管理多个相机，每个相机可独立配置：

```yaml
# 参数配置示例
open_type: ["sn", "sn"] # 按 SN 打开
cameras: ["DA123456", "DA789012"] # SN 列表
namespaces: ["/left", "/right"] # 话题前缀
```

## 使用示例

### 单相机启动

```bash
# 基本启动
ros2 run daheng_camera daheng_camera_node

# 带参数启动
ros2 run daheng_camera daheng_camera_node --ros-args \
    -p camera_name:="my_camera" \
    -p fps:=100.0 \
    -p exposure_time:=5000.0
```

### 多相机启动

```bash
ros2 run daheng_camera daheng_camera_multi --ros-args \
    -p open_type:=["sn","sn"] \
    -p cameras:=["DA123456","DA789012"] \
    -p namespaces:=["/left","/right"]
```

### Launch 文件示例

```python
# launch/daheng_camera.launch.py
from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    return LaunchDescription([
        Node(
            package='daheng_camera',
            executable='daheng_camera_node',
            name='daheng_camera',
            parameters=[{
                'camera_name': 'armor_camera',
                'fps': 120.0,
                'exposure_time': 3000.0,
                'analog_gain': 8.0,
                'flip': False,
                'camera_info_url': 'package://daheng_camera/config/MER-230-168U3C.yaml'
            }]
        )
    ])
```

### 查看图像

```bash
# 使用 rqt_image_view
ros2 run rqt_image_view rqt_image_view /camera/image_raw

# 使用 Foxglove Studio
# 订阅 /video (H.264 压缩视频，需配合 fake_camera 或其他编码节点)
```

## 相机标定

标定文件使用标准 ROS `camera_info_manager` 格式，存放于 `config/` 目录：

```yaml
# config/MER-230-168U3C.yaml
image_width: 1920
image_height: 1200
camera_name: MER-230-168U3C
camera_matrix:
  rows: 3
  cols: 3
  data: [fx, 0, cx, 0, fy, cy, 0, 0, 1]
distortion_model: plumb_bob
distortion_coefficients:
  rows: 1
  cols: 5
  data: [k1, k2, p1, p2, k3]
```

## 依赖项

- ROS2 Humble
- Galaxy SDK (大恒相机 SDK)
- OpenCV
- `ifr_interface`, `ifr_watcher`

## 系统要求

- **Linux**: 安装 Galaxy SDK，确保 `gxiapi.so` 在库路径中
- **Windows**: 设置 `Daheng_Imaging_GalaxySDK` 环境变量

## 故障排除

| 问题         | 可能原因               | 解决方案                                |
| ------------ | ---------------------- | --------------------------------------- |
| 无法找到相机 | SDK 未安装或相机未连接 | 检查 SDK 安装和 USB/GigE 连接           |
| 图像花屏     | Bayer 格式设置错误     | 检查 `cvtype` 参数                      |
| 帧率低       | 曝光时间过长           | 降低曝光时间或增加增益                  |
| 内存泄漏     | 消费者未返还指针       | 确保使用 `camera_tools::RawIO` 正确返还 |
