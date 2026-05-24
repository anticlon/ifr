# fake_lidar

> 仿真定位节点

## 用途

本功能包提供基于速度指令的仿真定位功能，订阅 `cmd_vel` 速度指令，积分计算位姿并通过 TF 发布。用于无真实雷达时的导航算法调试和仿真测试。

## 节点

### FakeLidarNode

仿真定位节点，模拟雷达定位功能。

```bash
ros2 run fake_lidar fake_lidar_node
```

## 接口

### 订阅的话题

| 话题名     | 消息类型                  | 描述                            |
| ---------- | ------------------------- | ------------------------------- |
| `/cmd_vel` | `geometry_msgs/msg/Twist` | 机器人速度指令 (vx, vy, vtheta) |

### 发布的 TF

| 父坐标系     | 子坐标系    | 描述                         |
| ------------ | ----------- | ---------------------------- |
| `lidar_init` | `lidar_now` | 当前位姿相对于初始位姿的变换 |

### 参数

| 参数名       | 类型     | 默认值         | 描述                                      |
| ------------ | -------- | -------------- | ----------------------------------------- |
| `frame_init` | `string` | `"lidar_init"` | 初始坐标系名称                            |
| `frame_now`  | `string` | `"lidar_now"`  | 当前坐标系名称                            |
| `cmd_vel`    | `string` | `"/cmd_vel"`   | 速度指令话题名                            |
| `period`     | `long`   | `10`           | TF 发布周期 (ms)，<0 表示仅在有速度时发布 |
| `factor`     | `double` | `0.01`         | 速度积分系数                              |

## 核心原则

### 1. 速度积分定位

通过积分速度指令估算位姿：

```cpp
// 机器人坐标系下的速度
vx = msg->linear.x;
vy = msg->linear.y;
vtheta = msg->angular.z;

// 转换到世界坐标系并积分
x += (vx * cos(theta) - vy * sin(theta)) * factor;
y += (vx * sin(theta) + vy * cos(theta)) * factor;
theta += vtheta * factor;
```

### 2. 运动学模型

假设机器人具有全向移动能力（如麦轮底盘）：

- `linear.x`: 前后方向速度
- `linear.y`: 左右方向速度
- `angular.z`: 旋转角速度

### 3. 两种发布模式

- **定时模式** (`period >= 0`): 按固定频率持续发布 TF
- **事件模式** (`period < 0`): 仅在接收到速度指令时更新并发布 TF

## 使用示例

### 基本启动

```bash
ros2 run fake_lidar fake_lidar_node
```

### 带参数启动

```bash
ros2 run fake_lidar fake_lidar_node --ros-args \
    -p frame_init:="odom" \
    -p frame_now:="base_link" \
    -p period:=20 \
    -p factor:=0.02
```

### Launch 文件示例

```python
from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    return LaunchDescription([
        Node(
            package='fake_lidar',
            executable='fake_lidar_node',
            name='fake_lidar',
            parameters=[{
                'frame_init': 'odom',
                'frame_now': 'base_link',
                'cmd_vel': '/cmd_vel',
                'period': 10,    # 100Hz
                'factor': 0.01
            }]
        )
    ])
```

### 配合键盘控制

```bash
# 终端1: 启动仿真定位
ros2 run fake_lidar fake_lidar_node

# 终端2: 启动键盘控制
ros2 run teleop_twist_keyboard teleop_twist_keyboard

# 终端3: 查看 TF
os2 run tf2_tools view_frames
```

### 发送测试速度

```bash
# 向前移动
ros2 topic pub /cmd_vel geometry_msgs/msg/Twist '{linear: {x: 1.0, y: 0.0}, angular: {z: 0.0}}'

# 旋转
ros2 topic pub /cmd_vel geometry_msgs/msg/Twist '{linear: {x: 0.0, y: 0.0}, angular: {z: 1.0}}'
```

## 依赖项

- ROS2 Humble
- `geometry_msgs`, `tf2_ros`

## 注意事项

1. **累积误差**: 积分定位会随时间累积误差，适合短期仿真
2. **系数调整**: `factor` 需根据实际仿真环境调整
3. **无碰撞检测**: 仅提供定位功能，不包含碰撞检测
4. **Z轴固定**: 仅支持 2D 平面定位

## 适用场景

- ✅ 算法离线调试
- ✅ 导航栈测试
- ✅ RViz 可视化演示
- ❌ 长期高精度定位（存在累积误差）
