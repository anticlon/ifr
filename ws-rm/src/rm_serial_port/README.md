# rm_serial_port

## 1. 包简介

`rm_serial_port` 是 RoboMaster 系统的**串口通信节点**，负责与下位机（STM32/MCU）进行串口通信，收发控制指令和传感器数据。

### 主要功能
- **IMU 数据接收**：接收陀螺仪数据，发布 TF 变换
- **目标数据发送**：将视觉跟踪结果发送给下位机
- **裁判系统数据接收**：解析并发布裁判系统数据包
- **运动控制**：接收导航/cmd_vel指令，转换为底盘控制命令

### 调用流程
```
接收目标/运动指令 -> 数据打包 -> 串口发送
串口接收 -> 数据解析 -> 发布ROS消息
```

## 2. 文件组织

```
rm_serial_port/
├── CMakeLists.txt           # 编译配置
├── package.xml              # 包依赖
├── README.md                # 本文件
├── include/rm_serial_port/  # 头文件
│   ├── SerialPortFullCtrl.h # 完整控制节点头文件
│   ├── SerialPortMotor.h    # 电机控制节点头文件
│   ├── TargetCalc.h         # 目标计算工具
│   └── packet.h             # 通信协议定义
├── lib/                     # 库文件
│   └── ...
├── launch/                  # Launch 文件
│   └── ...
└── src/                     # 源文件
    ├── SerialPortFullCtrl.cpp  # 完整控制实现（哨兵用）
    ├── SerialPortMotor.cpp     # 云台控制实现（步兵/英雄用）
    ├── TargetCalc.cpp          # 目标计算实现
    └── CoordinateDisplay.cpp   # 坐标显示工具
```

## 3. 对外接口 (ROS2 Topic)

### 3.1 Subscribers (输入)

| Topic | 类型 | 说明 |
|-------|------|------|
| `/rm/tracker/target` | `rm_interface::msg::RmTarget` | 视觉跟踪目标信息 |
| `/cmd_vel` | `geometry_msgs::msg::Twist` | 导航速度指令 |
| `/serial/referee/GameStatus` | `rm_referee_interface::msg::GameStatus` | 比赛状态（判断是否在比赛中） |

### 3.2 Publishers (输出)

| Topic | 类型 | 说明 |
|-------|------|------|
| `/rm/self_team` | `ifr_interface::msg::Team` | 己方队伍颜色（RED/BLUE） |
| `/serial/use_forecast` | `std_msgs::msg::Bool` | 是否启用预测模式 |
| `/serial/send` | `rm_common::msg::RmSerialData` | 发送给下位机的数据（调试） |
| `/serial/receive` | `rm_common::msg::RmSerialData` | 从下位机接收的数据（调试） |
| `/tf` | `tf2_msgs::msg::TFMessage` | 云台坐标变换（odom->gimbal） |

### 3.3 裁判系统消息 (输出)

| Topic | 类型 | 说明 |
|-------|------|------|
| `/serial/referee/GameStatus` | `rm_referee_interface::msg::GameStatus` | 比赛状态 |
| `/serial/referee/GameResult` | `rm_referee_interface::msg::GameResult` | 比赛结果 |
| `/serial/referee/GameRobotHP` | `rm_referee_interface::msg::GameRobotHP` | 机器人血量 |
| `/serial/referee/EventData` | `rm_referee_interface::msg::EventData` | 场地事件 |
| `/serial/referee/GameRobotStatus` | `rm_referee_interface::msg::GameRobotStatus` | 机器人状态 |
| `/serial/referee/Buff` | `rm_referee_interface::msg::Buff` | 能量机关状态 |
| `/serial/referee/RobotHurt` | `rm_referee_interface::msg::RobotHurt` | 伤害信息 |
| `/serial/referee/ShootData` | `rm_referee_interface::msg::ShootData` | 射击数据 |
| `/serial/referee/BulletRemaining` | `rm_referee_interface::msg::BulletRemaining` | 剩余弹量 |
| `/serial/referee/SentryInfo` | `rm_referee_interface::msg::SentryInfo` | 哨兵信息 |

## 4. 数据流说明

```
视觉控制流:
┌────────────────────┐
│ rm_armor_processor │
│ (目标跟踪)         │
└────────┬───────────┘
         │ /rm/tracker/target
         ▼
┌────────────────────┐     ┌───────────────┐
│  rm_serial_port    │────▶│   串口发送    │
│  (本节点)          │     │  (云台控制)   │
└────────────────────┘     └───────────────┘

导航控制流:
┌────────────────────┐
│       Nav2         │
│    (导航系统)      │
└────────┬───────────┘
         │ /cmd_vel
         ▼
┌────────────────────┐     ┌───────────────┐
│  rm_serial_port    │────▶│   串口发送    │
│  (本节点)          │     │  (底盘控制)   │
└────────────────────┘     └───────────────┘

传感器数据流:
┌───────────────┐     ┌────────────────────┐
│   串口接收    │────▶│  rm_serial_port    │
│  (IMU数据)    │     │  (本节点)          │
└───────────────┘     └────────┬───────────┘
                               │ /tf, /rm/self_team
                               ▼
                         ┌───────────────┐
                         │   其他节点    │
                         └───────────────┘
```

## 5. 节点类型

### 5.1 SerialPortMotor (步兵/英雄用)
仅控制云台指向目标，不包含底盘控制。

### 5.2 SerialPortFullCtrl (哨兵用)
完整控制节点，包含：
- 云台指向控制
- 底盘运动控制（接收 /cmd_vel）
- 自动陀螺模式切换
- 裁判系统数据解析

## 6. 参数配置

| 参数名 | 默认值 | 说明 |
|--------|--------|------|
| `yaw_follow` | 0.1 | 导航时云台跟随系数 |
| `cmd_vel_max` | 1.0 | 最大速度限幅 |
| `no_get_no_send` | false | 是否开启"无接收不发送"保护 |

## 7. 通信协议

串口通信包含两类数据：
1. **IMU 数据包**：包含陀螺仪姿态信息
2. **裁判系统数据包**：符合 RoboMaster 裁判系统协议规范

参见 `include/rm_serial_port/packet.h` 了解详细协议定义。
