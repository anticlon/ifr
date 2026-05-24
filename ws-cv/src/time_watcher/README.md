# time_watcher

> 处理时间分析工具

## 用途

本功能包提供图像/数据处理流程的时间分析功能。通过在各处理阶段插入时间戳记录点，统计并发布端到端处理延迟及各阶段耗时，帮助优化系统性能。

## 节点

### TimeWatcherNode

时间分析节点，收集并统计各记录点的时间信息。

```bash
ros2 run time_watcher time_watcher_node
```

## 接口

### 订阅的话题

| 话题名              | 消息类型                              | 描述       |
| ------------------- | ------------------------------------- | ---------- |
| `/ifr/time_watcher` | `ifr_interface/msg/TimeWatcherRecord` | 时间记录点 |

### 发布的话题

| 话题名                    | 消息类型                        | 描述             | 频率             |
| ------------------------- | ------------------------------- | ---------------- | ---------------- |
| `/ifr/time_watcher/stats` | `ifr_interface/msg/TimeWatcher` | 处理时间统计信息 | 每完成一个数据包 |

## 核心原则

### 1. 时间戳记录机制

数据包在流经各个处理节点时，记录经过时间戳：

```
数据包 (id=123)
    │
    ▼ [t1] 相机采集
采集节点 ──► 记录点1
    │
    ▼ [t2] 预处理完成
预处理节点 ──► 记录点2
    │
    ▼ [t3] 检测完成
检测节点 ──► 记录点3
    │
    ▼ [t4] 跟踪完成
跟踪节点 ──► 记录点4
```

### 2. 消息定义

#### TimeWatcherRecord (记录点)

```yaml
id: 123 # 数据包 ID
time: # 记录时间
  sec: 1234567890
  nanosec: 123456789
```

#### TimeWatcher (统计结果)

```yaml
steps: 4                             # 步骤数量
times:                               # 各步骤耗时
  - sec: 0, nanosec: 5000000         # step1: 5ms (t2-t1)
  - sec: 0, nanosec: 8000000         # step2: 8ms (t3-t2)
  - sec: 0, nanosec: 2000000         # step3: 2ms (t4-t3)
```

### 3. 数据包识别

使用时间戳或序列号作为数据包 ID，确保同一数据包的记录点能被正确关联：

```cpp
// 相机采集时生成 ID
record.id = camera_timestamp;

// 下游节点使用相同的 ID
record.id = received_image.header.stamp;
```

### 4. 自动步骤检测

节点自动检测数据流的步骤数量：

```cpp
class StepAnalysis {
    CountType count;  // 检测到的步骤数

    // 根据记录点数量动态调整
    CountType record(const IdType &id);
};
```

## 使用示例

### 启动监控

```bash
ros2 run time_watcher time_watcher_node
```

### 在节点中发送记录点

```cpp
#include "ifr_interface/msg/time_watcher_record.hpp"
#include <rclcpp/rclcpp.hpp>

class ProcessorNode : public rclcpp::Node {
    rclcpp::Publisher<ifr_interface::msg::TimeWatcherRecord>::SharedPtr pub_time_;

public:
    ProcessorNode() : Node("processor") {
        pub_time_ = this->create_publisher<ifr_interface::msg::TimeWatcherRecord>(
            "/ifr/time_watcher", rclcpp::SensorDataQoS());
    }

    void process(const sensor_msgs::msg::Image::SharedPtr img) {
        // 记录进入时间
        ifr_interface::msg::TimeWatcherRecord record;
        record.id = img->header.stamp.sec * 1000000000ULL + img->header.stamp.nanosec;
        record.time = this->now();
        pub_time_->publish(record);

        // 处理图像...
    }
};
```

### 查看统计结果

```bash
# 查看时间统计
ros2 topic echo /ifr/time_watcher/stats
```

### 示例输出

```bash
$ ros2 topic echo /ifr/time_watcher/stats
steps: 5
times:
- sec: 0
  nanosec: 2300000      # 相机采集→接收: 2.3ms
- sec: 0
  nanosec: 15000000     # 预处理: 15ms
- sec: 0
  nanosec: 8000000      # 目标检测: 8ms
- sec: 0
  nanosec: 2000000      # 目标跟踪: 2ms
```

## 典型应用场景

### 视觉处理管道分析

```
[相机] ──5ms──► [预处理] ──15ms──► [检测] ──8ms──► [跟踪] ──2ms──► [输出]
     t0              t1               t2           t3            t4

总延迟: 30ms
FPS上限: 33fps
```

### 识别性能瓶颈

通过时间分布可以快速定位最耗时的处理阶段，进行针对性优化。

## 依赖项

- `ifr_interface`, `ifr_common`
- `std_msgs`, `builtin_interfaces`

## 注意事项

1. **时钟同步**: 所有节点使用 ROS 时钟，确保时间一致性
2. **数据包 ID**: 需要各节点正确传递和识别数据包 ID
3. **队列管理**: 内部队列大小为 100，超过会丢弃旧数据
4. **时间精度**: 纳秒级精度，但受系统调度影响可能有抖动

## 性能提示

| 考虑因素 | 建议                             |
| -------- | -------------------------------- |
| 发布频率 | 每帧都发布，Topic 订阅者自行过滤 |
| 队列大小 | 100 个记录，适合 120fps 流       |
| 网络开销 | 记录点消息很小，开销可忽略       |
