# all-in-one

感知所有环境

## 项目目录结构

```
all-in-one/
├── 📁 ws-rm/src              # RoboMaster主工作空间
│   ├── rm_armor_finder/      # 装甲板检测
│   ├── rm_armor_processor/   # 装甲板处理
│   ├── rm_sentry_ai/         # 哨兵AI系统
│   ├── rm_aim_launch/        # 视觉瞄准启动配置
│   ├── rm_sentry_launch/     # 哨兵系统启动配置
│   ├── rm_serial_port/       # 串口通信
│   ├── rm_interface/         # 接口定义
│   ├── rm_common/            # 通用工具库
│   ├── rm_referee_interface/ # 裁判系统接口
│   ├── rm_fake_referee/      # 模拟裁判系统
│   ├── rm_nav2_bringup/      # Nav2导航启动
│   ├── rm_gimbal_description/# 云台描述文件
│   └── ifr_pointcloud_to_laserscan/ # 点云转激光扫描
│
├── 📁 ws-cv/src              # 通用视觉工作空间
│   ├── daheng_camera/        # 大恒相机驱动
│   ├── fake_camera/          # 虚拟相机
│   ├── camera_tools/         # 相机工具
│   ├── ifr_auto_actions/     # 自动动作
│   ├── ifr_algorithm_sort/   # 排序算法
│   ├── ifr_common/           # 通用库
│   ├── ifr_interface/        # 接口定义
│   ├── ifr_watcher/          # 监控工具
│   ├── ifr_web_api/          # Web API
│   ├── img_saver/            # 图像保存
│   ├── fake_lidar/           # 虚拟激光雷达
│   ├── tester/               # 测试工具
│   ├── time_watcher/         # 时间监控
│   └── ros_foxglove_msgs/    # Foxglove消息定义
│
├── 📁 ws-buff/src            # 能量机关(Buff)工作空间(废弃, 逐步合入ws-rm)
│   ├── buff_tracker/         # Buff追踪器
│   ├── buff_calculator/      # Buff计算器
│   ├── buff_launch/          # Buff启动配置
│   ├── daheng_camera/        # 大恒相机驱动
│   ├── fake_camera/          # 虚拟相机
│   ├── ifr_common/           # 通用库
│   ├── ifr_interface/        # 接口定义
│   ├── ifr_watcher/          # 监控工具
│   ├── rm_common/            # RM通用库
│   ├── rm_interface/         # RM接口
│   ├── rm_serial_port/       # 串口通信
│   ├── rm_referee_interface/ # 裁判系统接口
│   ├── rm_fake_referee/      # 模拟裁判系统
│   └── rm_gimbal_description/# 云台描述
│
├── 📁 ws-rc/                 # RoboCon工作空间
│   ├── rc24_ball_detect/     # 球检测
│   ├── rc24_dog_aruco/       # Aruco标记检测
│   ├── rc24_volleyball/      # 排球检测
│   ├── rc24_white_line_detect/ # 白线检测
│   ├── rc24_zed_volleyball/  # ZED排球检测
│   └── rc_serial_lib/        # 串口库
│
├── 📁 ws-zed/                # ZED相机工作空间(第三方依赖)
│   └── zed-ros2-wrapper/     # ZED ROS2封装
│
├── 📁 ws-sentry-lib/         # 哨兵依赖库工作空间(第三方依赖)
│   ├── BehaviorTree.CPP/     # 行为树库
│   ├── BehaviorTree.ROS2/    # ROS2行为树
│   ├── FAST_LIO/             # 激光雷达惯性里程计
│   ├── livox_ros_driver2/    # Livox激光雷达驱动
│   ├── Livox-SDK2/           # Livox SDK
│   ├── navigation2/          # Nav2导航
│   └── dll/                  # 动态链接库
│
├── 📁 tools/                 # 构建和开发工具
│   ├── builder.py            # 统一构建脚本
│   ├── init.py               # 初始化脚本
│   ├── task.py               # 任务管理
│   └── _common.py            # 公共工具函数
│
├── 📁 data/                  # 数据文件
│   └── img_saver/            # 图像保存目录
│
├── 📁 deploy/                # 部署工具 (逐步弃用)
│
├── 📁 tasks/                 # 系统服务定义文件(.service)
│
├── 📁 records/               # 录制的ROS2 bag数据
│
├── 📁 logs/                  # 日志文件
│
├── 📄 source.bash            # 环境变量配置
├── 📄 init.bash              # 初始化脚本
├── 📄 port.bash              # 端口配置
├── 📄 task.bash              # 任务脚本, 用于管理各个程序的自启
└── 📄 .vscode/               # VSCode配置
```

### 工作空间说明

| 工作空间        | 用途                                        |
| --------------- | ------------------------------------------- |
| `ws-rm`         | RoboMaster视觉与控制系统                    |
| `ws-cv`         | 通用视觉与工具                              |
| `ws-rc`         | RoboCup竞赛专用模块                         |
| `ws-zed`        | ZED立体相机支持                             |
| `ws-sentry-lib` | 哨兵机器人第三方依赖库 (导航、SLAM、行为树) |

## 构建命令

本项目使用统一的构建脚本 `tools/builder.py` 来管理所有工作空间的构建。

每个工作空间下都有独立的 `build.bash` 脚本，用于代理到统一的构建工具。

### 快速构建

进入任意工作空间的 `src` 目录，执行对应的 `build.bash`:

```bash
# ws-rm
cd ws-rm/src
./build.bash              # 构建所有包
./build.bash --aim        # 只构建视觉瞄准相关包 (步兵/英雄)
./build.bash --sentry     # 只构建哨兵系统相关包
# ws-cv
cd ws-cv/src
./build.bash              # 构建所有包 (跳过测试包)
# ws-buff
cd ws-buff/src
./build.bash              # 构建所有包
# ws-rc
cd ws-rc/src
./build.bash              # 构建所有包
# ws-zed
cd ws-zed/src
./build.bash              # 构建所有包
```

### 构建选项

所有 `build.bash` 脚本支持以下通用选项:

```bash
./build.bash --help              # 显示帮助信息
./build.bash --clear             # 清除构建缓存 (build/, install/, log/)
./build.bash --DEBUG             # Debug 模式构建
./build.bash --BUILD_TYPE Debug  # 指定构建类型 (Debug/Release/MinSizeRel/RelWithDebInfo)
./build.bash --workers 8         # 指定并行构建线程数 (默认 16)
./build.bash --no_build          # 跳过构建步骤
./build.bash --no_detail         # 不显示详细日志
./build.bash --graph             # 生成包的依赖拓扑图

# 包选择选项
./build.bash --pSelect pkg1,pkg2    # 只构建指定包
./build.bash --pSkip pkg1,pkg2      # 跳过指定包
./build.bash --pSelectRe "regex"    # 使用正则表达式选择包
./build.bash --pSkipRe "regex"      # 使用正则表达式跳过包
./build.bash --pStart pkg_name      # 从指定包开始构建 (拓扑排序后)
./build.bash --pEnd pkg_name        # 构建到指定包为止 (包含依赖)

# 测试
./build.bash --test              # 构建后执行单元测试
```
