# rm_gimbal_description

## 1. 包简介

`rm_gimbal_description` 是 RoboMaster 系统的**机器人描述包**，使用 URDF/Xacro 定义云台的机械结构和坐标变换关系。

### 主要功能
- **机械结构定义**：定义云台、相机等连杆和关节
- **坐标变换**：提供相机到世界坐标系的 TF 变换
- **可视化模型**：提供 RViz 可视化的机器人模型

## 2. 文件组织

```
rm_gimbal_description/
├── CMakeLists.txt        # 编译配置
├── package.xml           # 包依赖
├── README.md             # 本文件
└── urdf/                 # URDF/Xacro 文件
    ├── rm_gimbal.xacro   # 主描述文件
    └── ...
```

## 3. 坐标系定义

单位和方向遵循 [ROS REP-0103](https://www.ros.org/reps/rep-0103.html) 规范。

### 3.1 主要坐标系

```
odom
└── gimbal_middle_link (yaw_joint)
    └── gimbal_link (pitch_joint)
        └── camera_link (camera_joint)
            └── camera_optical_link (camera_optical_joint)
```

| 坐标系 | 说明 |
|--------|------|
| `odom` | 以云台中心为原点的惯性坐标系 |
| `gimbal_middle_link` | Yaw 轴旋转后的坐标系 |
| `gimbal_link` | Pitch 轴旋转后的坐标系 |
| `camera_link` | 相机安装位置坐标系 |
| `camera_optical_link` | 相机光学坐标系（Z轴朝前） |

### 3.2 关节定义

| 关节名 | 类型 | 父坐标系 | 子坐标系 | 说明 |
|--------|------|----------|----------|------|
| `yaw_joint` | revolute | odom | gimbal_middle_link | Yaw 轴旋转 |
| `pitch_joint` | revolute | gimbal_middle_link | gimbal_link | Pitch 轴旋转 |
| `camera_joint` | fixed | gimbal_link | camera_link | 相机安装位置 |
| `camera_optical_joint` | fixed | camera_link | camera_optical_link | 光学坐标系转换 |

## 4. 使用说明

### 4.1 生成 URDF

```bash
xacro rm_gimbal.xacro > rm_gimbal.urdf
```

### 4.2 在 Launch 中使用

```python
import os
from ament_index_python.packages import get_package_share_directory
import xacro
from launch_ros.actions import Node

# 处理 xacro 文件
xacro_file = os.path.join(
    get_package_share_directory("rm_gimbal_description"),
    "urdf", "rm_gimbal.xacro"
)
robot_desc = xacro.process_file(xacro_file).toxml()

# 启动 robot_state_publisher
robot_state_publisher_node = Node(
    package="robot_state_publisher",
    executable="robot_state_publisher",
    parameters=[{"robot_description": robot_desc}],
    output="screen"
)
```

## 5. 坐标变换流程

```
相机检测到目标 (camera_optical_link)
           │
           ▼
camera_optical_joint (Z轴朝前 -> X轴朝前)
           │
           ▼
camera_link (相机安装位置)
           │
           ▼
camera_joint (固定变换)
           │
           ▼
gimbal_link (Pitch 轴)
           │
           ▼
pitch_joint (Pitch 旋转)
           │
           ▼
gimbal_middle_link (Yaw 轴)
           │
           ▼
yaw_joint (Yaw 旋转)
           │
           ▼
odom (世界坐标系)
```

## 6. 依赖关系

- **xacro**: Xacro 文件处理
- **robot_state_publisher**: 发布 TF 变换
