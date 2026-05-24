# rm_common

## 1. 包简介

`rm_common` 是 RoboMaster 视觉系统的**公共库包**，提供常量定义、工具函数和数据结构，被其他多个包依赖。

### 主要功能
- **常量定义**：装甲板尺寸、机器人类型等物理常量
- **数据转换**：与裁判系统数据包格式之间的转换
- **公共数据结构**：共享的数据定义

## 2. 文件组织

```
rm_common/
├── CMakeLists.txt              # 编译配置
├── package.xml                 # 包依赖
├── README.md                   # 本文件
├── include/rm_common/          # 头文件
│   ├── defs.h                  # 常量定义（装甲板尺寸、机器人类型等）
│   └── referee_datas.h         # 裁判系统数据结构
└── src/                        # 源文件
    └── empty.cpp               # 占位文件（主要为头文件库）
```

## 3. 主要常量定义

### 3.1 装甲板尺寸 (mm)

```cpp
namespace const_values {
    arm_l_h = 55.78     // 灯条高度
    arm_h = 127.2       // 装甲板高度
    arm_sm_w = 132.0    // 小装甲板宽度
    arm_lg_w = 225.4    // 大装甲板宽度
}
```

### 3.2 装甲板数字识别图像尺寸

```cpp
arm_number_pixel_w = 20  // 透射变换后的宽度
arm_number_pixel_h = 28  // 透射变换后的高度
```

### 3.3 机器人类型 (RobotType)

| ID | 类型 | 说明 |
|----|------|------|
| 1 | HERO_1 | 英雄机器人 |
| 2 | ENGINEER_2 | 工程机器人 |
| 3 | INFANTRY_3 | 步兵机器人 |
| 4 | INFANTRY_4 | 步兵机器人 |
| 5 | INFANTRY_5 | 步兵机器人 |
| 6 | AERIAL_6 | 空中机器人 |
| 7 | SENTRY_7 | 哨兵机器人 |
| 8 | DARTS_8 | 飞镖 |
| 9 | RADAR_9 | 雷达 |

### 3.4 装甲板类型 (armor_id::Type)

| ID | 类型 | 装甲板数量 | 尺寸 |
|----|------|-----------|------|
| 1 | ENGINEER_2 | 4 | 小装甲 |
| 2 | INFANTRY_3 | 4 | 小装甲 |
| 3 | INFANTRY_4 | 4 | 小装甲 |
| 4 | INFANTRY_5 | 4 | 小装甲 |
| 5 | HERO_1 | 4 | 大装甲 |
| 6 | BALANCE_3 | 2 | 大装甲 |
| 7 | BALANCE_4 | 2 | 大装甲 |
| 8 | BALANCE_5 | 2 | 大装甲 |
| 9 | OUTPOST | 3 | 小装甲 |
| 10 | BASE_SM | 3 | 小装甲 |
| 11 | SENTRY_7 | 4 | 小装甲 |
| 12 | BASE_LG | 3 | 大装甲 |

## 4. 依赖关系

```
rm_common
├── ifr_interface    # 基础接口定义
├── rm_interface     # RoboMaster 接口定义
└── rm_referee_interface  # 裁判系统接口
```

其他包依赖于 rm_common：
- `rm_armor_finder`
- `rm_armor_processor`
- `rm_serial_port`
- `rm_sentry_ai`
- `rm_fake_referee`
