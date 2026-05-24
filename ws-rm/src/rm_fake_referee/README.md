# rm_fake_referee

## 1. 包简介

`rm_fake_referee` 是 RoboMaster 系统的**仿真裁判系统节点**，用于在没有真实裁判系统的情况下模拟裁判系统数据，便于开发和测试。

### 主要功能
- **仿真比赛状态**：模拟比赛进行中的状态数据
- **仿真血量信息**：模拟各机器人血量变化
- **仿真剩余弹量**：模拟弹丸消耗
- **测试场景模拟**：支持特定测试场景的仿真

### 使用场景
- 开发调试阶段无需连接真实裁判系统
- 仿真环境中测试哨兵 AI 决策逻辑
- 测试裁判系统数据解析功能

## 2. 文件组织

```
rm_fake_referee/
├── CMakeLists.txt           # 编译配置
├── package.xml              # 包依赖
├── README.md                # 本文件
├── include/rm_fake_referee/ # 头文件
│   └── ...
├── config/                  # 配置文件
│   └── ...
├── launch/                  # Launch 文件
│   └── ...
└── src/                     # 源文件
    └── node.cpp             # 主节点实现
```

## 3. 对外接口 (ROS2 Topic)

### 3.1 Publishers (输出)

仿真裁判系统消息，与真实裁判系统消息格式一致：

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
┌────────────────────┐
│  rm_fake_referee   │
│  (本节点)          │
│  仿真裁判数据      │
└────────┬───────────┘
         │ 发布裁判系统消息
         ▼
┌──────────────────────────────┐
│     rm_sentry_ai / 其他      │
│     (消费裁判系统数据)       │
└──────────────────────────────┘
```

## 5. 与真实裁判系统的区别

| 特性 | rm_fake_referee | 真实裁判系统 |
|------|-----------------|-------------|
| 数据来源 | 软件仿真 | 官方裁判系统串口 |
| 数据准确性 | 可配置 | 真实比赛数据 |
| 使用场景 | 开发调试 | 正式比赛 |
| 启动方式 | ROS2 节点启动 | 硬件连接自动接收 |

## 6. 依赖关系

- **rm_referee_interface**: 使用裁判系统消息定义
- **rm_common**: 使用常量定义

## 7. 启动方式

通常通过 launch 文件启动：
```bash
ros2 launch rm_sentry_launch xxx.launch.py
# 或
ros2 run rm_fake_referee rm_fake_referee_node
```
