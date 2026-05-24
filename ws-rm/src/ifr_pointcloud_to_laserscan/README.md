# ifr_pointcloud_to_laserscan

## 1. 包简介

`ifr_pointcloud_to_laserscan` 是 RoboMaster 系统的**点云转激光扫描节点**，将 3D 点云数据转换为 2D 激光扫描数据，用于 Nav2 导航避障。

### 主要功能
- **点云降维**：将 3D 点云投影为 2D 激光扫描
- **高度过滤**：可配置高度范围，过滤不需要的点
- **动态启用**：支持运行时动态开启/关闭

### 调用流程
```
接收点云 -> 高度过滤 -> 角度投影 -> 距离计算 -> 发布激光扫描
```

## 2. 文件组织

```
ifr_pointcloud_to_laserscan/
├── CMakeLists.txt                # 编译配置
├── package.xml                   # 包依赖
├── README.md                     # 本文件
├── include/ifr_pointcloud_to_laserscan/  # 头文件
│   └── pointcloud_to_laserscan_node.hpp  # 主节点头文件
└── src/                          # 源文件
    └── pointcloud_to_laserscan_node.cpp  # 主节点实现
```

## 3. 对外接口 (ROS2 Topic)

### 3.1 Subscribers (输入)

| Topic | 类型 | 说明 |
|-------|------|------|
| `cloud_in` | `sensor_msgs::msg::PointCloud2` | 输入点云数据 |
| `/lidar/dyn_scan` | `std_msgs::msg::Bool` | 动态控制开关（可选） |

### 3.2 Publishers (输出)

| Topic | 类型 | 说明 |
|-------|------|------|
| `scan` | `sensor_msgs::msg::LaserScan` | 输出的激光扫描数据 |

## 4. 参数配置

| 参数名 | 默认值 | 说明 |
|--------|--------|------|
| `target_frame` | "" | 目标坐标系（空字符串表示使用输入坐标系） |
| `transform_tolerance` | 0.01 | 变换容差（秒） |
| `queue_size` | 硬件并发数 | 输入队列大小 |
| `min_height` | 最小 double | 最小高度过滤（米） |
| `max_height` | 最大 double | 最大高度过滤（米） |
| `angle_min` | -π | 最小角度（弧度） |
| `angle_max` | π | 最大角度（弧度） |
| `angle_increment` | π/180 | 角度增量（弧度） |
| `scan_time` | 1/30 | 扫描时间（秒） |
| `range_min` | 0.0 | 最小距离（米） |
| `range_max` | 最大 double | 最大距离（米） |
| `use_inf` | true | 无数据时是否使用无穷大 |
| `inf_epsilon` | 1.0 | 无穷大替代值偏移量 |

## 5. 数据流说明

```
┌────────────────────┐
│  Livox 激光雷达    │
│  或 其他点云源     │
└────────┬───────────┘
         │ cloud_in
         ▼
┌──────────────────────────────┐
│  ifr_pointcloud_to_laserscan │
│  (本节点)                    │
│  - 高度过滤                  │
│  - 投影到水平面              │
│  - 生成激光扫描              │
└────────┬─────────────────────┘
         │ scan
         ▼
┌────────────────────┐
│       Nav2         │
│  (导航/避障)       │
└────────────────────┘
```

## 6. 动态控制

通过 `/lidar/dyn_scan` 话题可动态启用/禁用扫描：

- `true`: 恢复正常高度过滤
- `false`: 提高 `min_height` 到 0.5 米，用于特定场景

## 7. 使用场景

### 7.1 哨兵导航
将 Livox 雷达的 3D 点云转换为 2D 激光扫描，供 Nav2 的代价地图使用。

### 7.2 参数建议

```yaml
# 用于地面机器人导航
min_height: 0.1    # 过滤地面点
max_height: 0.5    # 只保留较低障碍物
angle_min: -3.14159
angle_max: 3.14159
range_max: 30.0    # 最大检测距离
```

## 8. 依赖关系

- **sensor_msgs**: 传感器消息
- **laser_geometry**: 激光几何工具
- **tf2**: 坐标变换
- **message_filters**: 消息同步
