# rm_armor_processor

## 1. 包简介

`rm_armor_processor` 是 RoboMaster 视觉系统中的**目标跟踪与预测节点**，负责处理装甲板检测结果，进行目标跟踪、运动预测和弹道解算。

### 主要功能
- **目标跟踪**：使用 EKF (扩展卡尔曼滤波) 跟踪敌方机器人运动状态
- **装甲板匹配**：将检测到的装甲板与跟踪目标进行匹配
- **运动预测**：预测目标未来位置，补偿子弹飞行时间和系统延迟
- **数据转换**：将目标数据从相机坐标系转换到世界坐标系 (odom)

### 调用流程
```
接收装甲板列表 -> 坐标变换 -> 目标匹配 -> EKF更新 -> 状态预测 -> 发布目标信息
```

## 2. 文件组织

```
rm_armor_processor/
├── CMakeLists.txt           # 编译配置
├── package.xml              # 包依赖
├── README.md                # 本文件
├── include/rm_armor_processor/ # 头文件
│   ├── processor_node.hpp   # 主节点类
│   ├── tracker.hpp          # 目标跟踪器
│   └── extended_kalman_filter.hpp # EKF 实现
└── src/                     # 源文件
    ├── processor_node.cpp   # 主节点实现
    ├── tracker.cpp          # 跟踪器实现
    └── extended_kalman_filter.cpp # EKF 实现
```

## 3. 对外接口 (ROS2 Topic)

### 3.1 Subscribers (输入)

| Topic | 类型 | 说明 |
|-------|------|------|
| `/rm/finder/armors` | `rm_interface::msg::RmArmors` | 检测到的装甲板列表（来自 rm_armor_finder） |
| `/serial/use_forecast` | `std_msgs::msg::Bool` | 是否启用预测模式 |

### 3.2 Publishers (输出)

| Topic | 类型 | 说明 |
|-------|------|------|
| `/rm/tracker/target` | `rm_interface::msg::RmTarget` | 跟踪目标信息（主要输出） |
| `/rm/tracker/info` | `rm_interface::msg::RmTrackerInfo` | 跟踪器状态信息（调试） |
| `/tracker/marker` | `visualization_msgs::msg::MarkerArray` | RViz 可视化标记 |

### 3.3 Services (服务)

| Service | 类型 | 说明 |
|---------|------|------|
| `/rm/tracker/reset` | `std_srvs::srv::Trigger` | 重置跟踪器状态 |

## 4. EKF 状态说明

跟踪器使用 9 维状态向量描述目标运动：

```
state = [xc, v_xc, yc, v_yc, za, v_za, yaw, v_yaw, r]

其中：
- xc, yc: 机器人中心在 XOY 平面的位置
- v_xc, v_yc: 机器人中心速度
- za: 装甲板 Z 轴高度
- v_za: 高度变化速度
- yaw: 机器人朝向角
- v_yaw: 旋转角速度
- r: 机器人中心到装甲板的距离（半径）
```

## 5. 数据流说明

```
┌────────────────────┐
│  rm_armor_finder   │
│  (装甲板检测)      │
└────────┬───────────┘
         │ /rm/finder/armors
         ▼
┌────────────────────────┐     ┌──────────────┐
│   rm_armor_processor   │────▶│   TF变换     │
│   (本节点)             │     │ camera->odom │
└────────┬───────────────┘     └──────────────┘
         │
         │ /rm/tracker/target
         ▼
┌────────────────────────┐
│    rm_serial_port      │
│  (串口通信/控制指令)   │
└────────────────────────┘
```

## 6. 参数配置

| 参数名 | 默认值 | 说明 |
|--------|--------|------|
| `max_armor_distance` | 10.0 | 最大有效装甲板距离（米） |
| `tracker.max_match_distance` | 0.15 | 最大匹配距离 |
| `tracker.max_match_yaw_diff` | 1.0 | 最大匹配角度差 |
| `tracker.tracking_thres` | 5 | 确认跟踪阈值 |
| `tracker.lost_time_thres` | 0.3 | 丢失目标时间阈值（秒） |
| `ekf.sigma2_q_xyz` | 20.0 | 位置过程噪声 |
| `ekf.sigma2_q_yaw` | 100.0 | 角度过程噪声 |
| `ekf.sigma2_q_r` | 800.0 | 半径过程噪声 |
| `ekf.r_xyz_factor` | 0.05 | 位置测量噪声系数 |
| `ekf.r_yaw` | 0.02 | 角度测量噪声 |
| `target_frame` | "odom" | 目标坐标系 |

## 7. 跟踪状态

| 状态 | 说明 |
|------|------|
| `LOST` | 未找到目标，等待初始化 |
| `DETECTING` | 检测中，需要连续匹配确认 |
| `TRACKING` | 正常跟踪中 |
| `TEMP_LOST` | 临时丢失，使用预测值 |
