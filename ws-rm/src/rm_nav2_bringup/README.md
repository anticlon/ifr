# rm_nav2_bringup

## 1. 包简介

`rm_nav2_bringup` 是 RoboMaster 哨兵机器人的**导航启动包**，基于 Nav2 导航框架配置和启动导航系统。

### 主要功能
- **路径规划**：全局路径规划和局部路径规划
- **定位**：基于激光雷达或点云的定位
- **避障**：实时障碍物检测和避障
- **地图管理**：加载和保存地图

### 说明
本包基于 Nav2 官方 `nav2_bringup` 修改，适配 RoboMaster 哨兵机器人的导航需求。

## 2. 文件组织

```
rm_nav2_bringup/
├── CMakeLists.txt        # 编译配置
├── package.xml           # 包依赖
├── README.md             # 本文件
├── launch/               # Launch 文件
│   └── ...
├── maps/                 # 地图文件
│   └── ...
├── params/               # 参数配置文件
│   └── ...
├── rviz/                 # RViz 配置文件
│   └── ...
├── urdf/                 # URDF 文件
│   └── ...
└── worlds/               # Gazebo 世界文件
    └── ...
```

## 3. 核心组件

### 3.1 Nav2 主要节点

| 节点 | 功能 |
|------|------|
| `nav2_controller` | 局部路径规划和控制 |
| `nav2_planner` | 全局路径规划 |
| `nav2_bt_navigator` | 行为树导航器 |
| `nav2_recoveries` | 恢复行为 |
| `nav2_costmap_2d` | 代价地图 |
| `nav2_amcl` | 概率定位 |
| `nav2_lifecycle_manager` | 生命周期管理 |

### 3.2 输入/输出

| Topic | 类型 | 说明 |
|-------|------|------|
| `/scan` | `sensor_msgs::msg::LaserScan` | 激光雷达数据（输入） |
| `/odom` | `nav_msgs::msg::Odometry` | 里程计数据（输入） |
| `/cmd_vel` | `geometry_msgs::msg::Twist` | 速度指令（输出） |
| `/goal_pose` | `geometry_msgs::msg::PoseStamped` | 目标点（输入） |
| `/path` | `nav_msgs::msg::Path` | 规划路径（输出） |

## 4. 数据流说明

```
┌────────────────────────────────────────────────────────────┐
│                        传感器输入                           │
│  ┌──────────────┐  ┌──────────────┐  ┌──────────────┐     │
│  │    激光雷达   │  │    里程计    │  │     地图     │     │
│  └──────┬───────┘  └──────┬───────┘  └──────┬───────┘     │
└─────────┼─────────────────┼─────────────────┼──────────────┘
          │                 │                 │
          ▼                 ▼                 ▼
┌────────────────────────────────────────────────────────────┐
│                rm_nav2_bringup (本包)                       │
│                      Nav2 导航栈                           │
│  ┌────────────┐  ┌────────────┐  ┌────────────┐           │
│  │   定位     │  │  路径规划   │  │  运动控制   │           │
│  │  (AMCL)   │  │ (Planner)  │  │(Controller)│           │
│  └────────────┘  └────────────┘  └────────────┘           │
└─────────┬──────────────────────────────────────────────────┘
          │
          ▼
┌────────────────────┐
│    rm_serial_port  │
│   (底盘控制)       │
└────────────────────┘
```

## 5. 启动方式

### 5.1 启动导航

```bash
ros2 launch rm_nav2_bringup navigation_launch.py
```

### 5.2 带地图启动

```bash
ros2 launch rm_nav2_bringup bringup_launch.py map:=/path/to/map.yaml
```

### 5.3 在哨兵系统中启动

通过 `rm_sentry_launch` 启动：
```bash
ros2 launch rm_sentry_launch nav2.launch.py
```

## 6. 参数配置

主要配置文件位于 `params/` 目录：

- `nav2_params.yaml`: 主要导航参数
- `costmap_params.yaml`: 代价地图参数

### 6.1 关键参数

| 参数 | 说明 |
|------|------|
| `controller_server.ros__parameters.FollowPath.max_vel_x` | 最大前进速度 |
| `controller_server.ros__parameters.FollowPath.max_vel_theta` | 最大旋转速度 |
| `planner_server.ros__parameters.GridBased.tolerance` | 目标点容差 |

## 7. 依赖关系

- **navigation2**: Nav2 导航框架
- **nav2_msgs**: Nav2 消息定义
- **slam_toolbox**: SLAM 建图工具

## 8. 注意事项

1. 使用前需要配置好传感器（激光雷达或点云转激光）
2. 需要加载地图或启用 SLAM 实时建图
3. 代价地图参数需要根据实际场地调整
