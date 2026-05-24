# rm_sentry_ai

## 1. 包简介

`rm_sentry_ai` 是 RoboMaster 哨兵机器人的**自主决策节点**，基于 Behavior Tree (行为树) 实现哨兵的自主行为控制。

### 主要功能
- **行为树决策**：使用 BehaviorTree.CPP 实现复杂行为逻辑
- **裁判系统数据监听**：实时获取比赛状态、血量、弹量等信息
- **目标跟踪监听**：获取视觉检测到的敌方目标
- **导航控制**：调用 Nav2 导航接口进行路径规划
- **多条件决策**：基于血量、弹量、时间、位置等多因素决策

### 调用流程
```
接收传感器数据 -> 行为树决策 -> 执行动作 -> 发布控制指令
```

## 2. 文件组织

```
rm_sentry_ai/
├── CMakeLists.txt           # 编译配置
├── package.xml              # 包依赖
├── README.md                # 本文件
├── bt_nodes.xml             # 行为树节点定义
├── include/rm_sentry_ai/    # 头文件
│   └── bt/                  # 行为树节点头文件
│       └── ...
├── launch/                  # Launch 文件
│   └── ...
├── logs/                    # 日志目录
├── src/                     # 源文件
│   ├── node.cpp             # 主节点
│   ├── export_bt_xml.cpp    # 导出行为树XML
│   └── bt/                  # 行为树节点实现
│       └── ...
└── trees/                   # 行为树XML文件
    └── ...
```

## 3. 对外接口 (ROS2 Topic)

### 3.1 Subscribers (输入)

| Topic | 类型 | 说明 |
|-------|------|------|
| `/rm/tracker/target` | `rm_interface::msg::RmTarget` | 视觉跟踪目标 |
| `/serial/referee/GameStatus` | `rm_referee_interface::msg::GameStatus` | 比赛状态 |
| `/serial/referee/GameRobotHP` | `rm_referee_interface::msg::GameRobotHP` | 机器人血量 |
| `/serial/referee/GameRobotStatus` | `rm_referee_interface::msg::GameRobotStatus` | 机器人状态 |
| `/serial/referee/BulletRemaining` | `rm_referee_interface::msg::BulletRemaining` | 剩余弹量 |
| `/serial/referee/RobotHurt` | `rm_referee_interface::msg::RobotHurt` | 伤害信息 |
| `/serial/referee/EventData` | `rm_referee_interface::msg::EventData` | 场地事件 |
| `/serial/referee/ShootData` | `rm_referee_interface::msg::ShootData` | 射击数据 |

### 3.2 Publishers (输出)

| Topic | 类型 | 说明 |
|-------|------|------|
| `/cmd_vel` | `geometry_msgs::msg::Twist` | 导航速度指令 |
| `/navigate_to_pose/_action/goal` | `nav2_msgs::action::NavigateToPose` | 导航目标点 |
| `/rm/ai/switch_attack` | `std_msgs::msg::Bool` | 切换攻击状态 |
| `/rm/ai/switch_gyro` | `std_msgs::msg::Bool` | 切换陀螺状态 |

## 4. 行为树节点类型

### 4.1 条件节点 (Condition)

| 节点名 | 功能 |
|--------|------|
| `RmTargetUpdater` | 更新目标信息 |
| `PubCanInit` | 检查是否可以初始化 |

### 4.2 装饰器节点 (Decorator)

| 节点名 | 功能 |
|--------|------|
| `GameTimeCheck` | 检查比赛时间 |
| `HealthCheck` | 检查指定机器人血量 |
| `SelfHealthCheck` | 检查自身血量 |
| `BulletCheck17mm` | 检查17mm弹量 |
| `BulletCheck42mm` | 检查42mm弹量 |
| `BulletCheckCoin` | 检查金币数量 |
| `RecoveryHealthCheck` | 检查回血状态 |
| `HasAttackTarget` | 检查是否有攻击目标 |
| `NeedGyro` | 判断是否需要开启陀螺 |
| `CheckStatus` / `EnterStatus` / `ExitStatus` | 状态管理 |

### 4.3 动作节点 (Action)

| 节点名 | 功能 |
|--------|------|
| `RefereeSystemUpdate` | 更新裁判系统数据 |
| `Navigation` | 导航到指定位置 |
| `SwitchAttack` | 切换攻击/停火状态 |
| `SwitchGyro` | 切换陀螺状态 |

### 4.4 控制节点 (Control)

| 节点名 | 功能 |
|--------|------|
| `ParallelAsync` | 并行执行子节点 |
| `WaitFallback` | 等待回退 |

## 5. 数据流说明

```
┌─────────────────────────────────────────────────────────┐
│                    传感器输入                            │
│  ┌──────────────┐  ┌──────────────┐  ┌──────────────┐  │
│  │   裁判系统    │  │   视觉跟踪   │  │    导航      │  │
│  └──────┬───────┘  └──────┬───────┘  └──────┬───────┘  │
└─────────┼─────────────────┼─────────────────┼──────────┘
          │                 │                 │
          ▼                 ▼                 ▼
┌─────────────────────────────────────────────────────────┐
│              rm_sentry_ai (本节点)                       │
│                   行为树决策                             │
└────────┬────────────────────────────────────────────────┘
         │
    ┌────┴────┐
    ▼         ▼
┌────────┐  ┌──────────────┐
│  Nav2  │  │ rm_serial_port│
│(导航)  │  │ (控制指令)    │
└────────┘  └──────────────┘
```

## 6. 行为树配置

行为树文件位于 `trees/` 目录，使用 XML 格式定义。

主树文件：`root.xml`

支持 Groot2 可视化编辑，端口默认 `1667`。

## 7. 调试工具

### 7.1 Groot2 实时监控
启动时自动启动 Groot2 Publisher，可在 Groot2 软件中实时监控行为树状态。

### 7.2 行为树日志
自动记录行为树执行日志到 `logs/` 目录，格式为 `.btlog`，可用 Groot2 回放。

## 8. 依赖关系

- **behaviortree_cpp**: 行为树框架
- **behaviortree_ros2**: ROS2 行为树扩展
- **navigation2**: 导航系统
- **rm_interface**: 视觉接口
- **rm_referee_interface**: 裁判系统接口
- **rm_common**: 常量定义
