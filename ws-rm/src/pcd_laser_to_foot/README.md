# pcd_laser_to_foot

将激光雷达点云从激光坐标系变换到 `map` 坐标系，并保存为 PCD 文件。

## 功能

订阅激光点云话题（默认 `/Laser_map`），监听 TF 变换将点云变换到 `map` 坐标系，然后以 ASCII 格式保存为 `.pcd` 文件。常用于建图后保存完整地图点云。

## 节点

### PointCloudTransformer

作为 `rclcpp_components` 组件节点运行，挂载在组件容器中。

| 方向 | 接口 | 类型 | 说明 |
|------|------|------|------|
| 输入 | `/Laser_map` (可配置) | `sensor_msgs/PointCloud2` | 激光雷达点云 |
| 输入 | TF: `map` → 激光帧 | `tf2` | 坐标变换 |
| 输出 | PCD 文件 | ASCII (`FIELDS x y z intensity`) | 保存到磁盘 |

## 参数

| 参数 | 类型 | 默认值 | 说明 |
|------|------|--------|------|
| `save_dir` | string | `""` | PCD 保存目录。为空时自动回退到 `rm_localizer` 源码目录下的 `pcd_save` 文件夹 |
| `laser_map_topic` | string | `"/Laser_map"` | 输入点云话题名称 |

## 启动

```bash
ros2 launch pcd_laser_to_foot pcd_laser_to_foot.launch.py
```

使用组件容器（`rclcpp_components`）加载节点。

---

## slam_toolbox 2D 栅格建图

```bash
ros2 launch pcd_laser_to_foot slam_toolbox.py
```

启动 `sync_slam_toolbox_node`（同步模式 SLAM），用于 RoboMaster 哨兵建图场景。使用 Ceres Solver 后端，base_frame 为 `robot_center`，odom_frame 与 map_frame 均为 `map`（即不区分 odom 与 map，适合无里程计的场景）。

### 输入

| 方向 | 接口 | 类型 | 说明 |
|------|------|------|------|
| 输入 | `/scan` (可配置) | `sensor_msgs/LaserScan` | 激光雷达 2D 扫描数据 |
| 输入 | TF: `robot_center` → `laser_frame` | `tf2` | 激光雷达在机器人本体上的安装位姿 |
| 输入 | TF: `map` → `robot_center` | `tf2` | 初始位姿（由 SLAM 内部维护/发布） |

### 输出

| 方向 | 接口 | 类型 | 说明 |
|------|------|------|------|
| 输出 | `/map` | `nav_msgs/OccupancyGrid` | 2D 栅格占据地图 |
| 输出 | `/map_metadata` | `nav_msgs/MapMetaData` | 地图元数据（分辨率、尺寸、原点） |
| 输出 | `/map_updates` | `map_msgs/OccupancyGridUpdate` | 增量地图更新（用于实时可视化） |
| 输出 | TF: `map` → `robot_center` | `tf2` | SLAM 估计的机器人在地图中的位姿 |

### 关键参数说明

| 参数 | 值 | 说明 |
|------|----|------|
| `odom_frame` | `map` | 无独立 odom 坐标系，直接使用 map |
| `map_frame` | `map` | 地图坐标系 |
| `base_frame` | `robot_center` | 机器人本体中心（与 RoboMaster 哨兵车体对应） |
| `scan_topic` | `/scan` | 输入激光话题 |
| `mode` | `mapping` | 建图模式 |
| `resolution` | `0.05` | 地图分辨率 (m/cell) |
| `max_laser_range` | `10.0` | 激光最大有效距离 (m) |
| `do_loop_closing` | `false` | 回环检测关闭（适用于小范围建图） |
| `solver_plugin` | `CeresSolver` | 基于 Ceres 的图优化后端 |

## 文件结构

```
pcd_laser_to_foot/
├── CMakeLists.txt                       # ament_cmake_auto 构建
├── package.xml                          # 依赖: rclcpp, rclcpp_components, sensor_msgs, tf2_ros, tf2_sensor_msgs
├── config/
│   ├── default.yaml                     # PointCloudTransformer 节点参数
│   └── slam_toolbox.yaml                # slam_toolbox 同步 SLAM 参数
├── launch/
│   ├── pcd_laser_to_foot.launch.py      # 主启动文件（点云保存）
│   └── slam_toolbox.py                  # slam_toolbox 建图启动文件
├── include/pcd_laser_to_foot/
│   └── pointcloud_transformer.hpp       # 节点类声明
└── src/
    └── node.cpp                         # 核心实现
```

## 联合使用流程

1. 启动 `slam_toolbox.py` 进行 2D 栅格建图，建图完成后保持地图
2. 启动 `pcd_laser_to_foot.launch.py`，订阅 `/Laser_map` 点云并变换到 `map` 系后保存为 PCD
