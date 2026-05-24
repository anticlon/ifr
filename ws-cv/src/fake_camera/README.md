# fake_camera

> 视频文件仿真相机节点

## 用途

本功能包提供基于视频文件的仿真相机功能，用于离线调试、算法验证和演示。基于 FFmpeg 实现视频解码，支持多种视频编码格式，可同时发布原始图像和压缩视频流。

## 节点

### FakeCameraNode

视频仿真节点，从视频文件读取帧并发布为 ROS 图像消息。

```bash
ros2 run fake_camera fake_camera_node
```

## 接口

### 发布的话题

| 话题名                     | 消息类型                            | 描述                             | QoS        |
| -------------------------- | ----------------------------------- | -------------------------------- | ---------- |
| `/video`                   | `foxglove_msgs/msg/CompressedVideo` | 压缩视频流 (H.264/H.265/VP9/AV1) | SensorData |
| `/camera/image_raw`        | `sensor_msgs/msg/Image`             | 原始 RGB 图像                    | SensorData |
| `/camera/camera_info`      | `sensor_msgs/msg/CameraInfo`        | 相机参数                         | 持久化     |
| `/image_bayer/camera_info` | `sensor_msgs/msg/CameraInfo`        | 相机参数 (兼容格式)              | 持久化     |

### 参数

| 参数名           | 类型     | 默认值                       | 描述                            |
| ---------------- | -------- | ---------------------------- | ------------------------------- |
| `loop`           | `int`    | `-1`                         | 循环播放次数，-1 表示无限循环   |
| `delay`          | `double` | `5.0`                        | 启动延迟（秒）                  |
| `period`         | `double` | `0.0`                        | 循环间隔（秒）                  |
| `video`          | `string` | `"video.mp4"`                | 视频文件名（位于 `data/` 目录） |
| `frame_id`       | `string` | `"camera_optical_frame"`     | 坐标系名称                      |
| `device_name`    | `string` | `"MER-230-168U3C"`           | 设备名称（用于加载标定文件）    |
| `topic_video`    | `string` | `"/video"`                   | 视频流话题名                    |
| `topic_raw`      | `string` | `"/camera/image_raw"`        | 原始图像话题名                  |
| `topic_cam_info` | `string` | `"/image_bayer/camera_info"` | 相机参数话题名                  |
| `camera_name`    | `string` | `"dxi_camera"`               | 相机名称标识                    |

## 核心原则

### 1. FFmpeg 解码引擎

使用 FFmpeg 库进行视频解码，支持多种编码格式：

| 编码格式   | 容器格式      | BSF 过滤器         | 说明                |
| ---------- | ------------- | ------------------ | ------------------- |
| H.264      | MP4, MKV, FLV | `h264_mp4toannexb` | 需转换 Annex B 格式 |
| H.265/HEVC | MP4, MKV      | `hevc_mp4toannexb` | 需转换 Annex B 格式 |
| VP9        | WebM          | 无                 | 直接解码            |
| AV1        | MP4, MKV      | `av1_frame_split`  | 需帧分割处理        |

### 2. 双输出模式

同时发布压缩视频和原始图像：

```
视频文件 → FFmpeg 解码
               │
       ┌───────┴───────┐
       ▼               ▼
 压缩视频帧        原始视频帧
       │               │
       ▼               ▼
  /video        /camera/image_raw
 (H.264/...)    (sensor_msgs/Image)
```

### 3. 自动格式转换

如果视频格式不是 RGB24，自动使用 `sws_scale` 进行颜色空间转换：

```cpp
if (pix_fmt != AV_PIX_FMT_RGB24) {
    sws_getContext(width, height, src_fmt,
                   width, height, AV_PIX_FMT_RGB24,
                   SWS_POINT, nullptr, nullptr, nullptr);
}
```

### 4. 循环播放

支持配置循环次数和间隔：

```
loop = -1, period = 0  →  无限循环，无间隔
loop = 3, period = 2.0 →  播放3次，每次间隔2秒
delay = 5.0            →  首次启动延迟5秒
```

## 使用示例

### FFmpeg 依赖安装

```bash
sudo apt update
sudo apt install libavcodec-dev libavformat-dev libswscale-dev
```

### 快速启动

```bash
# 使用默认配置
ros2 run fake_camera fake_camera_node

# 指定视频文件
ros2 run fake_camera fake_camera_node --ros-args \
    -p video:="test.mp4" \
    -p loop:=-1 \
    -p delay:=3.0
```

### Launch 文件

```bash
ros2 launch fake_camera play.launch.py
```

### 自定义 Launch 配置

```python
# launch/play.launch.py
from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    return LaunchDescription([
        Node(
            package='fake_camera',
            executable='fake_camera_node',
            name='fake_camera',
            parameters=[{
                'video': 'armor_test.mp4',
                'loop': -1,
                'delay': 1.0,
                'period': 0.5,
                'device_name': 'MER-230-168U3C',
                'frame_id': 'camera_optical_frame'
            }]
        )
    ])
```

### 配合 Foxglove Studio

```bash
# 启动节点
ros2 run fake_camera fake_camera_node --ros-args -p video:="match.mp4"

# Foxglove Studio 订阅 /video 话题即可播放视频
```

## 文件结构要求

```
fake_camera/
├── data/
│   └── video.mp4          # 视频文件存放目录
├── launch/
│   └── play.launch.py     # 启动文件
└── ...

daheng_camera/
└── config/
    └── *.yaml             # 相机标定参数文件
```

## 视频准备建议

1. **分辨率**: 与目标相机一致，避免缩放带来的性能损耗
2. **帧率**: 推荐 30-120fps，与算法预期帧率匹配
3. **编码**: H.264 兼容性最好，VP9 无需 BSF 处理更快
4. **I帧间隔**: 越小越好，有利于随机访问和实时性

## FFmpeg 编码示例

```bash
# 转换为 H.264 (推荐)
ffmpeg -i input.mp4 -c:v libx264 -preset fast -tune zerolatency -g 30 output.mp4

# 转换为 H.265 (更小体积)
ffmpeg -i input.mp4 -c:v libx265 -preset fast -tune zerolatency -g 30 output.mp4

# 转换为 VP9 (无需 BSF)
ffmpeg -i input.mp4 -c:v libvpx-vp9 -deadline realtime output.webm
```

## 依赖项

- FFmpeg (libavcodec, libavformat, libavutil, libswscale)
- OpenCV
- `ifr_interface`, `camera_info_manager`, `image_transport`

## 性能提示

| 建议       | 说明                                     |
| ---------- | ---------------------------------------- |
| 预加载     | 视频文件会常驻内存，超大文件注意内存消耗 |
| I帧间隔    | 推荐 ≤30，减小解码延迟                   |
| 硬件加速   | 高分辨率视频可开启 GPU 解码              |
| 分辨率匹配 | 避免不必要的缩放运算                     |

## 故障排除

| 问题           | 原因           | 解决方案                         |
| -------------- | -------------- | -------------------------------- |
| 找不到视频文件 | 路径错误       | 确保文件位于 `data/` 目录        |
| 无法解码       | 编码格式不支持 | 转换为 H.264/H.265/VP9/AV1       |
| 播放卡顿       | 视频帧率过高   | 降低视频帧率或使用更快的编码预设 |
| 颜色异常       | 颜色空间不匹配 | 检查视频的颜色空间设置           |
| 循环播放失败   | 文件损坏       | 检查视频文件完整性               |

## 与真实相机的对比

| 特性       | 真实相机        | fake_camera       |
| ---------- | --------------- | ----------------- |
| 延迟       | 真实采集延迟    | 解码延迟          |
| 帧率稳定性 | 受光照/曝光影响 | 稳定              |
| Bayer 格式 | 支持            | 不支持 (输出 RGB) |
| 零拷贝     | 支持            | 不支持            |
| 调试便利性 | 需连接硬件      | 随时可用          |
