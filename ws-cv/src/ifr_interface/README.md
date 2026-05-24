# ifr_interface

> IFR 实验室自定义 ROS2 接口定义包

## 用途

本功能包定义了整个 `ws-cv` 工作空间使用的自定义消息、服务和动作类型，为各功能包提供统一的通信接口标准。

## 自定义接口

### 消息 (Messages)

#### BayerImage

| 字段名   | 类型              | 描述                                           |
| -------- | ----------------- | ---------------------------------------------- |
| `header` | `std_msgs/Header` | 标准消息头，包含时间戳和坐标系                 |
| `ctime`  | `uint64`          | 相机硬件时间戳                                 |
| `type`   | `uint8`           | 像素格式 (0-2bit: RG/GB/GR/BG, 3-7bit: 位深-1) |
| `height` | `uint32`          | 图像高度                                       |
| `width`  | `uint32`          | 图像宽度                                       |
| `data`   | `uint64`          | **内存指针** (仅进程内有效)                    |

> ⚠️ **重要**: `BayerImage` 使用内存指针实现零拷贝传输，必须在同一进程内使用。

#### CommonPtr

| 字段名 | 类型     | 描述         |
| ------ | -------- | ------------ |
| `ptr`  | `uint64` | 通用内存指针 |

用于 BayerImage 的指针返还机制。

#### CpuWatcherInfo

| 字段名  | 类型       | 描述                 |
| ------- | ---------- | -------------------- |
| `name`  | `string[]` | 线程名称列表         |
| `pid`   | `int32`    | 进程 ID              |
| `tid`   | `int32`    | 线程 ID              |
| `usage` | `float64`  | CPU 使用率 (0.0-1.0) |

#### CpuWatcherInfoArray

| 字段名  | 类型               | 描述             |
| ------- | ------------------ | ---------------- |
| `infos` | `CpuWatcherInfo[]` | CPU 监控信息数组 |

#### TimeWatcherRecord

| 字段名 | 类型                      | 描述       |
| ------ | ------------------------- | ---------- |
| `time` | `builtin_interfaces/Time` | 记录时间点 |
| `id`   | `int64`                   | 数据包 ID  |

用于时间分析，标记处理流程中的各个阶段。

#### TimeWatcher

| 字段名  | 类型                            | 描述       |
| ------- | ------------------------------- | ---------- |
| `steps` | `uint32`                        | 步骤数量   |
| `times` | `builtin_interfaces/Duration[]` | 各步骤耗时 |

#### Team

| 字段名 | 类型    | 描述     |
| ------ | ------- | -------- |
| `team` | `uint8` | 队伍标识 |

### 服务 (Services)

#### ThreadInfo

**请求:**

| 字段名 | 类型     | 描述          |
| ------ | -------- | ------------- |
| `name` | `string` | 线程/模块名称 |
| `pid`  | `int32`  | 进程 ID       |
| `tid`  | `int32`  | 线程 ID       |

**响应:**

| 字段名 | 类型    | 描述   |
| ------ | ------- | ------ |
| `val`  | `int32` | 返回值 |

用于向 `ifr_watcher` 注册线程信息以进行 CPU 监控。

## 核心原则

### 零拷贝传输设计

`BayerImage` 消息的核心设计目标是实现零拷贝图像传输：

1. **发布端**: 相机驱动直接将图像缓冲区指针封装到 `BayerImage` 消息
2. **消费端**: 图像处理器通过指针直接访问原始数据
3. **返还机制**: 消费完成后通过 `CommonPtr` 消息返还指针，触发内存释放

```
┌──────────────┐      BayerImage      ┌──────────────┐
│ 相机驱动节点   │ ───────────────────► │ 图像处理节点   │
│ (同一进程)    │    (包含数据指针)      │ (同一进程)     │
└──────────────┘                      └──────────────┘
       ▲                                      │
       │           CommonPtr                  │
       └──────────────────────────────────────┘
                     (返还指针)
```

### 时间戳同步

- `header.stamp`: ROS 时间戳，用于 ROS 系统内同步
- `ctime`: 相机硬件时间戳，用于精确测量采集延迟

## 依赖项

```xml
<depend>std_msgs</depend>
<depend>builtin_interfaces</depend>
<depend>sensor_msgs</depend>
<depend>geometry_msgs</depend>
<depend>visualization_msgs</depend>
<depend>tf2</depend>
```

## 使用示例

### 发布 BayerImage

```cpp
#include "ifr_interface/msg/bayer_image.hpp"

ifr_interface::msg::BayerImage msg;
msg.header.stamp = this->now();
msg.ctime = camera_timestamp;
msg.type = 0b0000'0000; // RG 格式, 8bit
msg.height = 1080;
msg.width = 1920;
msg.data = reinterpret_cast<uint64_t>(buffer_ptr);

publisher_bayer->publish(msg);
```

### 订阅 BayerImage

```cpp
#include "camera_tools/raw_io.hpp"

// 推荐使用 camera_tools::RawIO 封装类
daheng_camera::RawIO raw_io(node, handler_func, "/camera/");

// 处理函数
void handler(const daheng_camera::RawIO::Img::SharedPtr img,
             daheng_camera::RawIO::BackFunc back) {
    // 使用图像数据
    cv::Mat mat = daheng_camera::RawIO::getMat(img);

    // 处理完成后返还指针
    back();
}
```

## 注意事项

1. **进程限制**: `BayerImage` 的指针仅在同一进程内有效，跨进程通信时需使用标准 `sensor_msgs/Image`
2. **线程安全**: 指针的生命周期管理需要使用者保证线程安全
3. **内存对齐**: 确保指针指向的内存区域满足 Bayer 格式的对齐要求
