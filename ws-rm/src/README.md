# IFR ROS2 CV

> IFR 实验室 RoboMaster 计算机视觉 ROS2 包

本仓库包含 RoboMaster 比赛中视觉系统相关的 ROS2 包，包括装甲板检测、目标跟踪、串口通信、哨兵自主决策等功能。

## 1. 系统架构

```mermaid
flowchart TB

    subgraph SerialPart ["下位机通信"]
        direction LR
        Serial["串口IO<br>rm_serial_port"] --> MCUSentry["下位机 (MCU)"]
        Serial --> TF["TF树<br>读取陀螺仪数据"]
    end
    subgraph VisionSystem ["装甲板自瞄 (步兵/英雄/哨兵)"]
        direction TB
        Camera["相机<br>daheng_camera"]
        ArmorFinder["装甲板检测<br>rm_armor_finder"]
        ArmorProcessor["目标跟踪<br>rm_armor_processor"]

        Camera --> ArmorFinder
        ArmorFinder --> ArmorProcessor
        ArmorProcessor --> Serial
    end

    subgraph SentrySystem ["导航/决策 (哨兵)"]
        direction TB
        Livox["Livox 雷达"]
        LIO["定位 (LIO)<br>fast_lio"]
        Nav2["Nav2 导航"]
        Referee["裁判系统"]
        BehaviorTree["行为树决策<br>rm_sentry_ai"]


        Livox --> LIO
        LIO --> Nav2
        Referee --> BehaviorTree
        Nav2 --> Serial
        BehaviorTree --> Serial
    end
```

## 2. 包说明

### 2.1 接口定义包

| 包名                                                   | 说明                                          |
| ------------------------------------------------------ | --------------------------------------------- |
| [rm_interface](rm_interface/README.md)                 | RoboMaster 视觉接口定义（装甲板、目标等消息） |
| [rm_referee_interface](rm_referee_interface/README.md) | 裁判系统接口定义（比赛状态、血量等消息）      |
| [rm_common](rm_common/README.md)                       | 公共库（常量定义、工具函数）                  |

### 2.2 视觉处理包

| 包名                                               | 说明                   |
| -------------------------------------------------- | ---------------------- |
| [rm_armor_finder](rm_armor_finder/README.md)       | 装甲板检测节点         |
| [rm_armor_processor](rm_armor_processor/README.md) | 目标跟踪与预测节点     |
| [rm_power_rune](rm_power_rune/README.md)           | 能量机关瞄准（开发中） |

### 2.3 通信控制包

| 包名                                         | 说明             |
| -------------------------------------------- | ---------------- |
| [rm_serial_port](rm_serial_port/README.md)   | 串口通信节点     |
| [rm_fake_referee](rm_fake_referee/README.md) | 仿真裁判系统节点 |

### 2.4 哨兵系统包

| 包名                                                                 | 说明                         |
| -------------------------------------------------------------------- | ---------------------------- |
| [rm_sentry_ai](rm_sentry_ai/README.md)                               | 哨兵行为树决策节点           |
| [rm_nav2_bringup](rm_nav2_bringup/README.md)                         | Nav2 导航配置                |
| [ifr_pointcloud_to_laserscan](ifr_pointcloud_to_laserscan/README.md) | 点云转激光扫描               |
| [pcd_laser_to_foot](pcd_laser_to_foot/README.md)                     | 哨兵建图（包含三维二维建图） |

### 2.5 启动包

| 包名                                           | 说明             |
| ---------------------------------------------- | ---------------- |
| [rm_aim_launch](rm_aim_launch/README.md)       | 视觉瞄准启动配置 |
| [rm_sentry_launch](rm_sentry_launch/README.md) | 哨兵系统启动配置 |

### 2.6 工具包

| 包名                                                     | 说明           |
| -------------------------------------------------------- | -------------- |
| [rm_gimbal_description](rm_gimbal_description/README.md) | 云台 URDF 描述 |

## 3. 主要 Topic 列表

### 3.1 视觉相关

| Topic                | 类型                               | 说明               |
| -------------------- | ---------------------------------- | ------------------ |
| `/rm/finder/armors`  | `rm_interface::msg::RmArmors`      | 检测到的装甲板列表 |
| `/rm/tracker/target` | `rm_interface::msg::RmTarget`      | 跟踪目标信息       |
| `/rm/tracker/info`   | `rm_interface::msg::RmTrackerInfo` | 跟踪器调试信息     |

### 3.2 通信相关

| Topic             | 类型                           | 说明                 |
| ----------------- | ------------------------------ | -------------------- |
| `/rm/self_team`   | `ifr_interface::msg::Team`     | 己方队伍颜色         |
| `/serial/send`    | `rm_common::msg::RmSerialData` | 串口发送数据（调试） |
| `/serial/receive` | `rm_common::msg::RmSerialData` | 串口接收数据（调试） |

### 3.3 裁判系统

| Topic                             | 类型                                         | 说明       |
| --------------------------------- | -------------------------------------------- | ---------- |
| `/serial/referee/GameStatus`      | `rm_referee_interface::msg::GameStatus`      | 比赛状态   |
| `/serial/referee/GameRobotHP`     | `rm_referee_interface::msg::GameRobotHP`     | 机器人血量 |
| `/serial/referee/BulletRemaining` | `rm_referee_interface::msg::BulletRemaining` | 剩余弹量   |

### 3.4 导航相关

| Topic      | 类型                          | 说明         |
| ---------- | ----------------------------- | ------------ |
| `/cmd_vel` | `geometry_msgs::msg::Twist`   | 速度控制指令 |
| `/scan`    | `sensor_msgs::msg::LaserScan` | 激光扫描数据 |
| `/odom`    | `nav_msgs::msg::Odometry`     | 里程计数据   |

## 4. 快速开始

### 4.1 编译

> **提示**: 本项目使用统一的构建脚本进行构建，更多构建选项请参考项目根目录的 [README.md](../../README.md) 中的构建命令。

**快速构建**:

```bash
cd ws-rm/src
./build.bash              # 构建所有包
./build.bash --aim        # 只构建视觉瞄准相关包 (步兵/英雄)
./build.bash --sentry     # 只构建哨兵系统相关包 (等价于构建所有)
./build.bash --help       # 查看所有可用选项
```

**传统方式** (不推荐):

```bash
cd ws-rm
colcon build --symlink-install
```

### 4.2 启动步兵/英雄视觉

```bash
ros2 launch rm_aim_launch auto_aim.launch.py
```

### 4.3 启动哨兵系统

```bash
ros2 launch rm_sentry_launch sentry.launch.py
```

## 5. 依赖

- ROS2 Foxy/Galactic/Humble
- CUDA (用于 GPU 加速)
- OpenCV 4.x
- TensorRT (用于神经网络推理)
- Livox SDK (用于激光雷达，哨兵)

## 6. 文档

各包的详细文档请查看对应包的 `README.md`：

- [rm_armor_finder](rm_armor_finder/README.md) - 装甲板检测
- [rm_armor_processor](rm_armor_processor/README.md) - 目标跟踪
- [rm_serial_port](rm_serial_port/README.md) - 串口通信
- [rm_sentry_ai](rm_sentry_ai/README.md) - 哨兵决策
- [rm_sentry_launch](rm_sentry_launch/README.md) - 哨兵启动

## 7. 维护者

- **IFR 实验室**
- 联系邮箱: 2573580691@qq.com

## 8. 许可证

AGPLv3
