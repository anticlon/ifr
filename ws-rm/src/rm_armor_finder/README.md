# rm_armor_finder

## 1. 包简介

`rm_armor_finder` 是 RoboMaster 视觉系统中的**装甲板检测节点**，负责从相机图像中检测敌方装甲板的位置和类型。

### 主要功能
- **灯条检测**：基于颜色卷积在 CUDA 上快速提取敌方颜色灯条
- **灯条配对**：根据几何特征筛选并配对灯条，形成装甲板候选
- **数字识别**：使用神经网络识别装甲板上的数字，确定机器人类型
- **PnP 解算**：通过相机内参和装甲板 3D 模型，计算装甲板在相机坐标系中的位姿
- **三分法优化**：对 yaw 角进行优化，提高位姿估计精度

### 调用流程
```
Bayer图像输入 -> 颜色提取 -> 轮廓检测 -> 灯条筛选 -> 灯条配对 -> 装甲板识别 -> PnP解算 -> 发布装甲板信息
```

## 2. 文件组织

```
rm_armor_finder/
├── CMakeLists.txt          # 编译配置
├── package.xml             # 包依赖
├── README.md               # 本文件
├── config/                 # 配置文件
│   └── ...
├── include/rm_armor_finder/ # 头文件
│   ├── ArmorFinder.h       # 主检测器类
│   ├── Armor.h             # 装甲板数据结构
│   ├── PnP.h               # PnP 解算器
│   ├── Cudas.h             # CUDA 加速函数
│   └── helper.h            # 辅助函数
├── launch/                 # Launch 文件
│   └── ...
├── model/                  # 神经网络模型
│   └── ...
└── src/                    # 源文件
    ├── ArmorFinder.cpp     # 主检测逻辑实现
    ├── Armor.cpp           # 装甲板结构实现
    ├── PnP.cpp             # PnP 解算实现
    ├── Cudas.cu            # CUDA 核函数
    ├── ArmorIdentify.cpp   # 数字识别实现
    ├── ArmorSaver.cpp      # 数据保存工具
    ├── DebugPublisher.cpp  # 调试图像发布
    └── ippe.cpp            # IPPE 算法实现
```

## 3. 对外接口 (ROS2 Topic)

### 3.1 Subscribers (输入)

| Topic | 类型 | 说明 |
|-------|------|------|
| `/image_bayer/image` | `ifr_interface::msg::BayerImage` | Bayer 格式原始图像输入 |
| `/image_bayer/camera_info` | `sensor_msgs::msg::CameraInfo` | 相机内参信息（只需接收一次） |
| `/rm/self_team` | `ifr_interface::msg::Team` | 己方队伍颜色（RED/BLUE） |
| `/rm/aim_type` | `rm_interface::msg::AimType` | 当前瞄准模式（0=正常检测，其他=暂停） |

### 3.2 Publishers (输出)

| Topic | 类型 | 说明 |
|-------|------|------|
| `/rm/finder/armors` | `rm_interface::msg::RmArmors` | 检测到的装甲板列表（主要输出） |
| `/rm/finder/markers` | `visualization_msgs::msg::MarkerArray` | RViz 可视化标记 |
| `/rm/finder/debug/armor` | `geometry_msgs::msg::Pose` | 调试用装甲板位姿 |
| `/image_bayer/return_ptr` | `ifr_interface::msg::ImagePointer` | 图像内存回收指针 |

### 3.3 调试图像 Topic (通过参数启用)

| Topic | 类型 | 说明 |
|-------|------|------|
| `/rm/finder/debug/raw` | `foxglove_msgs::msg::ImageMarkerArray` | 原始图像 |
| `/rm/finder/debug/light` | `foxglove_msgs::msg::ImageMarkerArray` | 颜色提取结果 |
| `/rm/finder/debug/gray_gpu` | `foxglove_msgs::msg::ImageMarkerArray` | 灰度图（用于数字识别） |
| `/rm/finder/debug/number_sm` | `foxglove_msgs::msg::ImageMarkerArray` | 小装甲板数字识别区域 |
| `/rm/finder/debug/number_lg` | `foxglove_msgs::msg::ImageMarkerArray` | 大装甲板数字识别区域 |
| `/rm/finder/debug/img_markers` | `foxglove_msgs::msg::ImageMarkerArray` | 图像标记（灯条、装甲板等） |

## 4. 数据流说明

```
┌─────────────────┐
│   Bayer 相机    │
└────────┬────────┘
         │ /image_bayer/image
         ▼
┌──────────────────────┐     ┌─────────────────┐
│   rm_armor_finder    │────▶│  CUDA颜色提取   │
│   (本节点)           │     │  (红/蓝灯条)    │
└────────┬─────────────┘     └─────────────────┘
         │
         │ /rm/finder/armors
         ▼
┌──────────────────────┐
│   rm_armor_processor │
│   (目标跟踪/预测)    │
└──────────────────────┘
```

## 5. 依赖关系

- **CUDA**: 用于 GPU 加速图像处理
- **OpenCV**: 图像处理和轮廓检测
- **ifr_interface**: 接收 Bayer 图像和队伍信息
- **rm_interface**: 发布检测到的装甲板信息
- **rm_common**: 装甲板尺寸等常量定义
