# rm_sentry_launch

## 1. 包简介

`rm_sentry_launch` 是 RoboMaster 哨兵机器人的**总启动包**，用于组合启动哨兵自主运行所需的所有节点。

### 主要功能
- **一键启动**：启动哨兵运行的全部节点
- **模块组合**：支持按需启动不同功能模块
- **生命周期管理**：监控节点状态，异常时自动关闭

## 2. 文件组织

```
rm_sentry_launch/
├── CMakeLists.txt              # 编译配置
├── package.xml                 # 包依赖
├── README.md                   # 本文件
└── launch/                     # Launch 文件
    ├── sentry.launch.py        # 哨兵主启动文件
    ├── nav2.launch.py          # 导航启动
    ├── fast_lio.launch.py      # FAST-LIO 定位
    ├── livox_ros_driver.launch.py # Livox 雷达驱动
    ├── imu_filter.launch.py    # IMU 滤波
    ├── terrain_analysis.py     # 局部地形分析
    ├── terrain_analysis_ext.py # 扩展地形分析
    ├── localizer_launch.py     # ICP重定位（可选）
    ├── pc2scan.launch.py       # 点云转激光
    └── ...                     # 其他模块启动文件
```

## 3. Launch 文件说明

### 3.1 sentry.launch.py

哨兵总启动文件，启动以下模块：

| 模块 | 说明 |
|------|------|
| `livox_ros_driver` | Livox 激光雷达驱动，输出点云和原始 IMU |
| `imu_filter` | IMU 滤波，减少震动影响 |
| `fast_lio` | 基于 FAST-LIO 的实时定位，输出 odom 坐标系 |
| `nav2` | Nav2 导航系统，输出 /cmd_vel 控制信号 |
| `terrain_analysis` | 局部地形分析，从fast_lio注册点云构建21m×21m高程地图，输出/terrain_map |
| `terrain_analysis_ext` | 扩展地形分析，融合局部地形构建82m×82m大范围高程地图，输出/terrain_map_ext |
| `localizer` | ICP全局定位（默认关闭），纠正fast_lio长时间漂移，输出map→lidar_now坐标系变换 |
| `pc2scan` | 3D 点云转 2D 激光扫描，用于导航避障 |

### 3.2 各模块启动文件

| 文件 | 功能 |
|------|------|
| `nav2.launch.py` | 启动 Nav2 导航栈 |
| `fast_lio.launch.py` | 启动 FAST-LIO 定位 |
| `livox_ros_driver.launch.py` | 启动 Livox 雷达 |
| `imu_filter.launch.py` | 启动 IMU 滤波器 |
| `pc2scan.launch.py` | 启动点云转激光 |
| `terrain_analysis.py` | 启动局部地形分析节点 |
| `terrain_analysis_ext.py` | 启动扩展地形分析节点 |
| `localizer_launch.py` | 启动ICP全局重定位节点（可选） |
| `dll.launch.py` | 直接重定位（可选） |
| `slam_toolbox.py` | SLAM 建图（可选） |

## 4. 启动方式

### 4.1 启动哨兵全功能

```bash
ros2 launch rm_sentry_launch sentry.launch.py
```

### 4.2 单独启动导航

```bash
ros2 launch rm_sentry_launch nav2.launch.py
```

### 4.3 单独启动定位

```bash
ros2 launch rm_sentry_launch fast_lio.launch.py
```

## 5. 数据流说明

```
传感器层:
┌──────────────┐  ┌──────────────┐
│  Livox 雷达   │  │   原始 IMU   │
└──────┬───────┘  └──────┬───────┘
       │                 │
       ▼                 ▼
┌────────────────────────────────┐
│     livox_ros_driver           │
│     (点云 + 原始陀螺仪)         │
└────────────────────────────────┘
               │
       ┌───────┴──────────┐
       ▼                  ▼
┌──────────────┐   ┌──────────────┐
│ imu_filter   │   │  fast_lio    │
│ (滤波陀螺仪)  │   │ (定位+注册)  │
└──────┬───────┘   └──┬───┬───┬───┘
       │              │   │   │
       └──────┬───────┘   │   │
              │           │   │
       ┌──────┴──┐   ┌────┘   └──────┐
       ▼         ▼   ▼               ▼
┌──────────┐ ┌──────────┐  ┌──────────────┐
│ terrain_ │ │ terrain_ │  │  rm_localizer │
│ analysis │ │analysis_ │  │(ICP重定位,   │
│(局部地形) │ │ ext      │  │ 默认关闭)    │
│ /terrain_│ │(扩展地形) │  │ map→lidar_now│
│   map    │ │/terrain_ │  └──────┬───────┘
└────┬─────┘ │ map_ext  │         │
     │       └────┬─────┘         │
     └──────┬─────┘               │
            ▼                     │
       ┌──────────┐              │
       │  pc2scan  │             │
       │(点云转激光)│             │
       └────┬─────┘              │
            │                    │
            └────────┬───────────┘
                     ▼
       ┌─────────────────────┐
       │  Nav2 + rm_nav2_    │
       │  plugins (导航+地形) │
       └──────────┬──────────┘
                  │
          ┌───────┴───────┐
          ▼               ▼
   ┌──────────────┐ ┌──────────────┐
   │ rm_sentry_ai │ │rm_serial_port│
   │   (决策)     │ │  (底盘控制)  │
   └──────────────┘ └──────────────┘
```


## 6. 模块依赖关系

```
sentry.launch.py
├── livox_ros_driver.launch.py
│   └── 输出: /livox/lidar, /livox/imu
├── imu_filter.launch.py
│   └── 输入: /livox/imu
│   └── 输出: /livox/imu_filtered
├── fast_lio.launch.py
│   └── 输入: /livox/lidar, /livox/imu_filtered
│   └── 输出: /odom, /lidar_odometry, /registered_scan, tf(odom->lidar)
├── terrain_analysis.py
│   └── 输入: /lidar_odometry, /registered_scan
│   └── 输出: /terrain_map (局部高程地图, 21m×21m)
├── terrain_analysis_ext.py
│   └── 输入: /lidar_odometry, /registered_scan, /terrain_map
│   └── 输出: /terrain_map_ext (扩展高程地图, 82m×82m)
├── localizer_launch.py (可选, 默认关闭)
│   └── 输入: /cloud_registered_body, /Odometry
│   └── 输出: tf(map->lidar_now)
├── nav2.launch.py
│   └── 输入: /scan, /odom, /terrain_map, /terrain_map_ext
│   └── 输出: /cmd_vel
└── pc2scan.launch.py
    └── 输入: /livox/lidar
    └── 输出: /scan
```

## 7. 注意事项

1. **硬件依赖**：启动前确保 Livox 雷达已连接
2. **建图**：首次使用需要运行 SLAM 建图获取地图
3. **参数调整**：不同场地需要调整导航参数
4. **异常处理**：任一节点退出会导致全部节点关闭

## 8. 依赖关系

- **rm_nav2_bringup**: 导航配置
- **rm_nav2_plugins**: 自定义Nav2代价图层（消费terrain_map）
- **terrain_analysis**: 局部地形分析节点
- **terrain_analysis_ext**: 扩展地形分析节点
- **rm_localizer**: ICP重定位节点（可选）
- **rm_aim_launch**: 视觉瞄准（可选）
- **rm_fake_referee**: 仿真裁判（可选）
- **rm_sentry_ai**: 决策逻辑（可选）
