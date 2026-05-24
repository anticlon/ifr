# rm_referee_interface

## 1. 包简介

`rm_referee_interface` 是 RoboMaster 系统的**裁判系统消息接口包**，定义了与 RoboMaster 裁判系统通信使用的 ROS2 消息类型。

### 主要功能
- 定义裁判系统数据包的消息结构
- 提供标准化的裁判系统数据交换格式
- 支持比赛状态、机器人状态、血量、弹量等信息的传递

## 2. 文件组织

```
rm_referee_interface/
├── CMakeLists.txt           # 编译配置
├── package.xml              # 包依赖
├── README.md                # 本文件
└── msg/                     # 消息定义
    ├── GameStatus.msg       # 比赛状态
    ├── GameResult.msg       # 比赛结果
    ├── GameRobotHP.msg      # 机器人血量
    ├── EventData.msg        # 场地事件
    ├── GameRobotStatus.msg  # 机器人状态
    ├── Buff.msg             # 能量机关状态
    ├── RobotHurt.msg        # 机器人被击中信息
    ├── ShootData.msg        # 射击数据
    ├── BulletRemaining.msg  # 剩余弹量
    └── SentryInfo.msg       # 哨兵机器人信息
```

## 3. 消息定义详解

### 3.1 GameStatus (比赛状态)

```yaml
# 命令码: 0x0001, 频率: 1Hz
uint8 game_type           # 比赛类型 (1=机甲大师赛, 2=单项赛, 3=AI挑战赛, 4=联盟赛3V3, 5=联盟赛1V1)
uint8 game_progress       # 比赛阶段 (0=未开始, 1=准备, 2=自检, 3=5s倒计时, 4=对战中, 5=结算)
uint16 stage_remain_time  # 当前阶段剩余时间 (秒)
uint64 sync_time_stamp    # Unix时间戳
```

### 3.2 GameResult (比赛结果)

```yaml
# 命令码: 0x0002
uint8 winner              # 获胜方 (0=平局, 1=红方, 2=蓝方)
```

### 3.3 GameRobotHP (机器人血量)

```yaml
# 命令码: 0x0003, 频率: 1Hz
uint16 red_1              # 红方英雄血量
uint16 red_2              # 红方工程血量
uint16 red_3              # 红方步兵3血量
uint16 red_4              # 红方步兵4血量
uint16 red_5              # 红方步兵5血量
uint16 red_7              # 红方哨兵血量
uint16 red_outpost        # 红方前哨站血量
uint16 red_base           # 红方基地血量
uint16 blue_1             # 蓝方英雄血量
uint16 blue_2             # 蓝方工程血量
uint16 blue_3             # 蓝方步兵3血量
uint16 blue_4             # 蓝方步兵4血量
uint16 blue_5             # 蓝方步兵5血量
uint16 blue_7             # 蓝方哨兵血量
uint16 blue_outpost       # 蓝方前哨站血量
uint16 blue_base          # 蓝方基地血量
```

### 3.4 GameRobotStatus (机器人状态)

```yaml
# 命令码: 0x0201
uint8 robot_id            # 机器人ID
uint8 robot_level         # 机器人等级
uint16 current_hp         # 当前血量
uint16 maximum_hp         # 最大血量
uint16 shooter_heat_cooling_rate  # 枪口热量冷却速率
uint16 shooter_heat_limit         # 枪口热量上限
uint16 chassis_power_limit        # 底盘功率上限
```

### 3.5 Buff (能量机关状态)

```yaml
# 命令码: 0x0205
uint8 buff_type           # 能量机关类型
```

### 3.6 RobotHurt (伤害信息)

```yaml
# 命令码: 0x0206
uint8 armor_id            # 被击中装甲板ID
uint8 hurt_type           # 伤害类型
```

### 3.7 ShootData (射击数据)

```yaml
# 命令码: 0x0207
uint8 bullet_type         # 弹丸类型
uint8 shooter_id          # 发射机构ID
uint8 bullet_freq         # 弹丸射频
float32 bullet_speed      # 弹丸射速
```

### 3.8 BulletRemaining (剩余弹量)

```yaml
# 命令码: 0x0208
uint16 bullet_remaining_num_17mm   # 17mm弹丸剩余数量
uint16 bullet_remaining_num_42mm   # 42mm弹丸剩余数量
uint16 coin_remaining_num          # 剩余金币数量
```

### 3.9 SentryInfo (哨兵信息)

```yaml
# 命令码: 0x0209
uint16 hp                 # 哨兵血量
```

## 4. 消息使用说明

### 4.1 数据流向

```
┌──────────────────┐
│   裁判系统串口   │
└────────┬─────────┘
         │
         ▼
┌──────────────────┐
│  rm_serial_port  │
│  (串口通信节点)  │
└────────┬─────────┘
         │ 发布裁判系统消息
         ▼
┌─────────────────────────┐
│  rm_referee_interface   │
│  (消息定义)             │
└────────┬────────────────┘
         │
    ┌────┴────┐
    ▼         ▼
┌────────┐  ┌──────────────┐
│rm_sentry│  │ rm_fake_referee│
│_ai     │  │ (仿真)         │
└────────┘  └──────────────┘
```

### 4.2 使用示例

订阅比赛状态：
```cpp
sub_game_status = this->create_subscription<rm_referee_interface::msg::GameStatus>(
    "/serial/referee/GameStatus", 
    rclcpp::SensorDataQoS(),
    callback);
```

## 5. 依赖关系

本包只包含消息定义，依赖标准 ROS2 消息包：
- `std_msgs`
- `geometry_msgs`
- `builtin_interfaces`
