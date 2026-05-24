# img_saver

> 图像采集与保存工具

## 用途

本功能包提供图像自动采集和保存功能，订阅相机的 Bayer 格式图像流，转换为 PNG 格式保存到本地磁盘。适用于数据集制作、调试图像采集等场景。

## 节点

### ImageSaver

图像保存节点，自动监听 Bayer 图像流并按配置保存为 PNG。

```bash
ros2 run img_saver img_saver_node
```

## 接口

### 订阅的话题

| 话题名                     | 消息类型                       | 描述                         |
| -------------------------- | ------------------------------ | ---------------------------- |
| `/image_bayer/image`       | `ifr_interface/msg/BayerImage` | Bayer 格式图像输入           |
| `/image_bayer/camera_info` | `sensor_msgs/msg/CameraInfo`   | 相机参数（用于获取内参信息） |

### 发布的话题

无。

### 参数

| 参数名   | 类型     | 默认值   | 描述                                      |
| -------- | -------- | -------- | ----------------------------------------- |
| `dir`    | `string` | `"/tmp"` | 保存目录路径（支持 `~` 展开为用户主目录） |
| `period` | `double` | `1.0`    | 保存周期（秒），控制保存频率              |
| `max`    | `int`    | `200`    | 最大保存数量，达到后自动停止              |

## 核心原则

### 1. 时间戳命名保存

图像保存到以当前时间命名的子目录中：

```
~/
└── img_saver/
    └── 20250115-143052/      # 时间戳目录
        ├── 0.png
        ├── 1.png
        ├── 2.png
        └── ...
```

### 2. Bayer → BGR 转换

节点自动将 Bayer 格式转换为 BGR 格式保存：

```cpp
void image_input(const ImgIO::Img::SharedPtr msg, ImgIO::BackFunc back) {
    cv::Mat colorImage;
    // BayerBG 转换为 BGR
    cv::cvtColor(ImgIO::getMat(msg), colorImage, cv::COLOR_BayerBG2BGR);
    cv::imwrite(filename, colorImage);
    back();  // 返还指针
}
```

### 3. 频率控制

通过 `period` 参数控制保存频率，避免磁盘 I/O 瓶颈：

```
period = 1.0  →  每秒保存 1 张
period = 0.1  →  每秒保存 10 张
period = 0.0  →  每帧都保存（不推荐）
```

### 4. 自动停止机制

达到 `max` 指定数量后，节点自动停止保存并释放资源：

```cpp
if (count_ >= max_) {
    back();
    imgio.reset();  // 取消订阅
    RCLCPP_INFO_STREAM(this->get_logger(), "Saved " << count_ << " imgs, stop save");
    return;
}
```

## 使用示例

### 基本使用

```bash
# 基本启动（保存到 /tmp/<timestamp>/）
ros2 run img_saver img_saver_node

# 指定保存目录和频率
ros2 run img_saver img_saver_node --ros-args \
    -p dir:="~/dataset/armor" \
    -p period:=0.5 \
    -p max:=500
```

### 配合相机节点使用

```bash
# 终端1: 启动相机
ros2 run daheng_camera daheng_camera_node

# 终端2: 启动图像保存
ros2 run img_saver img_saver_node --ros-args -p dir:="~/capture"
```

### Launch 文件示例

```python
# launch/capture_dataset.launch.py
from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    return LaunchDescription([
        # 启动相机
        Node(
            package='daheng_camera',
            executable='daheng_camera_node',
            name='camera'
        ),
        # 启动图像保存
        Node(
            package='img_saver',
            executable='img_saver_node',
            name='img_saver',
            parameters=[{
                'dir': '~/dataset/armor_2025',
                'period': 0.2,  # 5Hz
                'max': 1000
            }]
        )
    ])
```

## 依赖项

```xml
<depend>rclcpp</depend>
<depend>camera_tools</depend>
<depend>ifr_interface</depend>
<depend>ifr_watcher</depend>
```

## 性能提示

| 参数     | 建议值     | 说明                          |
| -------- | ---------- | ----------------------------- |
| `period` | `0.1~1.0`  | 过小的周期会导致磁盘 I/O 压力 |
| `max`    | `100~1000` | 大量图像建议分批采集          |
| 磁盘类型 | SSD        | 机械硬盘可能成为瓶颈          |

## 注意事项

1. **磁盘空间**: 确保保存目录有足够空间（每张 PNG 约 1-5MB）
2. **权限**: 确保有写入目标目录的权限
3. **路径展开**: `~` 会自动展开为 `$HOME`，其他相对路径基于工作目录
4. **格式转换**: 使用 `cv::COLOR_BayerBG2BGR`，如相机使用其他 Bayer 格式需修改代码

## 故障排除

| 问题               | 原因             | 解决方案                            |
| ------------------ | ---------------- | ----------------------------------- |
| 无法获取 HOME 目录 | 环境变量未设置   | 使用绝对路径替代 `~`                |
| 无法创建目录       | 权限不足         | 检查目录权限或使用 `/tmp`           |
| 保存频率过低       | period 设置过大  | 减小 period 值                      |
| 图像花屏           | Bayer 格式不匹配 | 修改 `COLOR_BayerBG2BGR` 为对应格式 |
| 保存数量不足       | max 已达上限     | 重启节点或增大 max                  |
