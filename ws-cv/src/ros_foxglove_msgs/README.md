# foxglove_msgs

> Foxglove Studio 可视化消息包

## 用途

本功能包包含 Foxglove Studio 可视化工具支持的扩展消息类型，用于增强 ROS2 数据的可视化效果。Foxglove Studio 是一个强大的机器人数据可视化和调试工具。

## 消息类型

### CompressedVideo

压缩视频帧消息，用于在 Foxglove Studio 中播放 H.264/H.265/VP9/AV1 编码的视频流。

| 字段名      | 类型                      | 描述                                    |
| ----------- | ------------------------- | --------------------------------------- |
| `timestamp` | `builtin_interfaces/Time` | 帧时间戳                                |
| `frame_id`  | `string`                  | 坐标系名称                              |
| `data`      | `uint8[]`                 | 压缩视频帧数据                          |
| `format`    | `string`                  | 编码格式 (`h264`, `h265`, `vp9`, `av1`) |

#### 编码格式要求

**H.264**

- 使用 Annex B 格式
- 每帧包含完整 NAL 单元
- IDR 帧需包含 SPS NAL 单元

**H.265 (HEVC)**

- 使用 Annex B 格式
- 每帧包含完整 NAL 单元
- IRAP 帧需包含 VPS/SPS/PPS NAL 单元

**VP9**

- 每帧包含单个视频帧
- 无需额外处理

**AV1**

- 使用 "Low overhead bitstream format"
- 关键帧需包含 Sequence Header OBU

### ImageMarkerArray

图像标记数组，用于在图像上叠加可视化标记。

| 字段名    | 类型                               | 描述     |
| --------- | ---------------------------------- | -------- |
| `markers` | `visualization_msgs/ImageMarker[]` | 标记数组 |

### PointsAnnotation

点标注消息，用于绘制点集合。

| 字段名          | 类型                      | 描述       |
| --------------- | ------------------------- | ---------- |
| `timestamp`     | `builtin_interfaces/Time` | 时间戳     |
| `type`          | `int32`                   | 类型       |
| `points`        | `Point2[]`                | 点坐标数组 |
| `outline_color` | `Color`                   | 轮廓颜色   |
| `fill_color`    | `Color`                   | 填充颜色   |
| `thickness`     | `float64`                 | 线宽       |

### CircleAnnotation

圆形标注消息。

| 字段名          | 类型                      | 描述     |
| --------------- | ------------------------- | -------- |
| `timestamp`     | `builtin_interfaces/Time` | 时间戳   |
| `position`      | `Point2`                  | 圆心位置 |
| `diameter`      | `float64`                 | 直径     |
| `outline_color` | `Color`                   | 轮廓颜色 |
| `fill_color`    | `Color`                   | 填充颜色 |
| `thickness`     | `float64`                 | 线宽     |

### TextAnnotation

文本标注消息。

| 字段名       | 类型                      | 描述     |
| ------------ | ------------------------- | -------- |
| `timestamp`  | `builtin_interfaces/Time` | 时间戳   |
| `position`   | `Point2`                  | 文本位置 |
| `text`       | `string`                  | 文本内容 |
| `font_size`  | `float64`                 | 字体大小 |
| `text_color` | `Color`                   | 文本颜色 |

### ImageAnnotations

图像标注集合。

| 字段名      | 类型                      | 描述     |
| ----------- | ------------------------- | -------- |
| `timestamp` | `builtin_interfaces/Time` | 时间戳   |
| `circles`   | `CircleAnnotation[]`      | 圆形标注 |
| `points`    | `PointsAnnotation[]`      | 点标注   |
| `texts`     | `TextAnnotation[]`        | 文本标注 |

### Point2

2D 点坐标。

| 字段名 | 类型      | 描述   |
| ------ | --------- | ------ |
| `x`    | `float64` | X 坐标 |
| `y`    | `float64` | Y 坐标 |

### Color

颜色定义。

| 字段名 | 类型      | 描述               |
| ------ | --------- | ------------------ |
| `r`    | `float64` | 红色分量 (0.0-1.0) |
| `g`    | `float64` | 绿色分量 (0.0-1.0) |
| `b`    | `float64` | 蓝色分量 (0.0-1.0) |
| `a`    | `float64` | 透明度 (0.0-1.0)   |

## 使用示例

### 发布压缩视频

```cpp
#include "foxglove_msgs/msg/compressed_video.hpp"

foxglove_msgs::msg::CompressedVideo msg;
msg.timestamp = this->now();
msg.frame_id = "camera_optical_frame";
msg.format = "h264";  // 或 "h265", "vp9", "av1"
msg.data.resize(packet.size);
memcpy(msg.data.data(), packet.data, packet.size);

publisher_video_->publish(msg);
```

### 添加图像标注

```cpp
#include "foxglove_msgs/msg/image_annotations.hpp"
#include "foxglove_msgs/msg/circle_annotation.hpp"

foxglove_msgs::msg::ImageAnnotations annotations;
annotations.timestamp = this->now();

foxglove_msgs::msg::CircleAnnotation circle;
circle.timestamp = this->now();
circle.position.x = 100.0;
circle.position.y = 200.0;
circle.diameter = 50.0;
circle.outline_color.r = 1.0;
circle.outline_color.g = 0.0;
circle.outline_color.b = 0.0;
circle.thickness = 2.0;

annotations.circles.push_back(circle);
publisher_annotations_->publish(annotations);
```

## Foxglove Studio 配置

### 1. 安装 Foxglove Studio

```bash
# 下载并安装
# https://foxglove.dev/download
```

### 2. 连接 ROS2

1. 启动 Foxglove Studio
2. 选择 "Open connection..."
3. 选择 "Rosbridge (ROS 1 & 2)"
4. 输入 `ws://localhost:8765` (默认 rosbridge 端口)

### 3. 添加可视化面板

- **Image**: 显示图像 (`/camera/image_raw`)
- **Video**: 播放压缩视频 (`/video`)
- **Image Annotations**: 显示标注叠加
- **Plot**: 绘制数据曲线
- **3D**: 显示 TF 和点云

## 依赖项

```xml
<depend>visualization_msgs</depend>
```

## 相关链接

- [Foxglove Studio](https://foxglove.dev/)
- [Foxglove Documentation](https://docs.foxglove.dev/)
- [GitHub - foxglove/schemas](https://github.com/foxglove/schemas)

## 平台兼容性

支持 ROS1 (Noetic) 和 ROS2 (Humble+)，通过条件编译自动适配。

## 许可证

MIT License
