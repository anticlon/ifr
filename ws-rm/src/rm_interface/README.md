# rm_interface

## 1. 包简介

`rm_interface` 是 RoboMaster 视觉系统的**自定义消息接口包**，定义了视觉节点之间通信使用的 ROS2 消息类型。

### 主要功能
- 定义装甲板检测、目标跟踪相关的消息结构
- 提供标准化的数据交换格式

## 2. 文件组织

```
rm_interface/
├── CMakeLists.txt        # 编译配置
├── package.xml           # 包依赖
├── README.md             # 本文件
└── msg/                  # 消息定义
    ├── RmArmor.msg       # 单个装甲板信息
    ├── RmArmors.msg      # 装甲板列表
    ├── RmRobotType.msg   # 机器人类型
    ├── RmTarget.msg      # 跟踪目标信息
    └── RmTrackerInfo.msg # 跟踪器状态信息
```

## 3. 消息定义详解

### 3.1 RmArmor (单个装甲板)

```yaml
uint8 type                      # 装甲板类型ID (1-12)
float32 distance_to_image_center # 距离图像中心点的距离
geometry_msgs/Pose pose         # 位姿 (位置+姿态)
```

### 3.2 RmArmors (装甲板列表)

```yaml
std_msgs/Header header          # 时间戳和坐标系
RmArmor[] armors                # 装甲板数组
```

### 3.3 RmTarget (跟踪目标)

```yaml
std_msgs/Header header          # 数据生成时刻
builtin_interfaces/Time receive_time  # 原数据输入时刻
bool has_target                 # 是否有目标
uint8 type                      # 目标类型
geometry_msgs/Point position    # 目标位置 (odom坐标系)
geometry_msgs/Vector3 velocity  # 移动速度
float64 yaw                     # 朝向角
float64 v_yaw                   # 旋转角速度
float64 radius_1                # 装甲板半径1
float64 radius_2                # 装甲板半径2（4装甲板车辆有两个半径）
float64 dz                      # 两组装甲板的高度差
```

### 3.4 RmTrackerInfo (跟踪器信息)

```yaml
float64 position_diff           # 测量和预测的位置差异
float64 yaw_diff                # 测量和预测的角度差异
geometry_msgs/Point position    # 未经过滤的位置
float64 yaw                     # 未经过滤的偏航角
```

### 3.5 RmRobotType (机器人类型)

```yaml
uint8 type                      # 机器人类型ID
```

## 4. 消息类型对应关系

| 消息类型 | 用途 | 生产者 | 消费者 |
|----------|------|--------|--------|
| RmArmors | 检测结果 | rm_armor_finder | rm_armor_processor |
| RmTarget | 跟踪目标 | rm_armor_processor | rm_serial_port |
| RmTrackerInfo | 调试用 | rm_armor_processor | 调试用 |

## 5. 类型 ID 映射

参见 `rm_common` 包中的 `defs.h` 文件，包含详细的装甲板类型和机器人类型定义。

## 6. 依赖关系

本包只包含消息定义，依赖标准 ROS2 消息包：
- `std_msgs`
- `geometry_msgs`
- `builtin_interfaces`
