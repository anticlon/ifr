# ifr_algorithm_sort

> SORT 多目标跟踪算法库

## 用途

本功能包实现了 SORT (Simple Online and Realtime Tracking) 多目标跟踪算法，支持任意维度的边界框跟踪。专为 RoboMaster 机器人竞赛的视觉感知系统设计，用于跟踪装甲板、能量机关等目标。

## 算法简介

SORT 是一种简单高效的在线跟踪算法，核心思想是：

1. **卡尔曼滤波**: 预测目标下一帧位置
2. **匈牙利算法**: 匹配检测结果与预测轨迹
3. **生命周期管理**: 处理目标的创建、更新和删除

算法特点：

- ✅ 简单高效，实时性好
- ✅ 支持任意维度 (2D/3D)
- ✅ 不依赖深度学习，轻量级
- ✅ 适用于线性运动场景

## 核心组件

### SORT 类模板

```cpp
template<size_t dim_>
class SORT;
```

#### 模板参数

| 参数   | 描述       | 示例                   |
| ------ | ---------- | ---------------------- |
| `dim_` | 边界框维度 | `2` (2D框), `3` (3D框) |

#### 构造函数参数

| 参数           | 类型     | 默认值 | 描述                               |
| -------------- | -------- | ------ | ---------------------------------- |
| `min_hits`     | `int`    | `3`    | 最小命中次数，超过此数量才会输出   |
| `max_age`      | `int`    | `1`    | 最大消失帧数，超过此值未匹配则删除 |
| `iouThreshold` | `double` | `0.3`  | IOU 匹配阈值                       |

#### 主要方法

| 方法                                   | 返回类型             | 描述                           |
| -------------------------------------- | -------------------- | ------------------------------ |
| `handle(std::vector<BBox> detections)` | `std::vector<TBox>&` | 处理一帧检测结果，返回跟踪结果 |

### 类型定义

```cpp
// 边界框类型 (float, dim 维)
template<size_t dim>
using BBox = BoundingBox<float, dim>;

// 跟踪框类型
template<size_t dim>
struct TrackingBox {
    int id;          // 跟踪 ID
    BBox<dim> box;   // 边界框
};

// 简写别名
template<size_t dim>
using TBox = TrackingBox<dim>;
```

### BoundingBox 模板

```cpp
template<typename T, size_t N>
struct BoundingBox {
    std::array<T, N> min;  // 最小值 (x1, y1, ...)
    std::array<T, N> max;  // 最大值 (x2, y2, ...)

    // 计算与另一框的 IOU
    double calculateIOU(const BoundingBox& other) const;

    // 计算面积/体积
    T area() const;
};
```

## 使用示例

### 2D 目标跟踪

```cpp
#include "ifr_algorithm_sort/SORT.hpp"

// 创建 2D SORT 跟踪器
ifr_algorithm_sort::SORT<2> tracker(3, 1, 0.3);

// 处理每一帧
void processFrame(const std::vector<cv::Rect>& detections) {
    // 转换检测结果
    std::vector<ifr_algorithm_sort::SORT<2>::BBox> boxes;
    for (const auto& det : detections) {
        ifr_algorithm_sort::SORT<2>::BBox box;
        box.min = {static_cast<float>(det.x), static_cast<float>(det.y)};
        box.max = {static_cast<float>(det.x + det.width),
                   static_cast<float>(det.y + det.height)};
        boxes.push_back(box);
    }

    // 跟踪
    auto& results = tracker.handle(boxes);

    // 输出结果
    for (const auto& res : results) {
        std::cout << "ID: " << res.id << ", Box: ["
                  << res.box.min[0] << ", " << res.box.min[1] << ", "
                  << res.box.max[0] << ", " << res.box.max[1] << "]\n";
    }
}
```

### 3D 目标跟踪

```cpp
#include "ifr_algorithm_sort/SORT.hpp"

// 创建 3D SORT 跟踪器 (x, y, z)
ifr_algorithm_sort::SORT<3> tracker(3, 2, 0.3);

// 3D 检测结果
struct Detection3D {
    float x, y, z;      // 中心点
    float w, h, d;      // 长宽高
};

void processFrame3D(const std::vector<Detection3D>& detections) {
    std::vector<ifr_algorithm_sort::SORT<3>::BBox> boxes;
    for (const auto& det : detections) {
        ifr_algorithm_sort::SORT<3>::BBox box;
        box.min = {det.x - det.w/2, det.y - det.h/2, det.z - det.d/2};
        box.max = {det.x + det.w/2, det.y + det.h/2, det.z + det.d/2};
        boxes.push_back(box);
    }

    auto& results = tracker.handle(boxes);
    // ...
}
```

### 在 ROS2 节点中使用

```cpp
#include <rclcpp/rclcpp.hpp>
#include "ifr_algorithm_sort/SORT.hpp"

class ArmorTracker : public rclcpp::Node {
    ifr_algorithm_sort::SORT<2> sorter_{3, 1, 0.3};

public:
    ArmorTracker() : Node("armor_tracker") {
        // 订阅检测结果...
    }

    void onDetection(const DetectionMsg::SharedPtr msg) {
        std::vector<ifr_algorithm_sort::SORT<2>::BBox> boxes;
        // 填充检测结果...

        auto& tracks = sorter_.handle(boxes);

        // 发布跟踪结果...
    }
};
```

## 核心原则

### 1. 卡尔曼滤波预测

每个目标对应一个卡尔曼滤波器，状态向量包含位置和速度：

```cpp
template<size_t dim>
class KalmanTracker {
    cv::KalmanFilter kf;  // 2*dim 维状态 (位置+速度)
    // ...
};
```

### 2. 匈牙利算法匹配

将预测框与检测框的 1-IOU 作为代价矩阵，求解最优分配：

```cpp
// 构建代价矩阵 (1 - IOU)
for (i in trackers)
    for (j in detections)
        cost[i][j] = 1 - predicted[i].calculateIOU(detections[j]);

// 匈牙利算法求解
HungarianAlgorithm::Solve(cost, n_trackers, n_detections, assignment);
```

### 3. 生命周期管理

- **创建**: 未匹配的检测 → 新跟踪器
- **更新**: 匹配的检测 → 卡尔曼更新
- **删除**: 连续 `max_age` 帧未匹配 → 删除
- **输出**: 命中次数 ≥ `min_hits` 才输出

### 4. 高维支持

通过模板参数支持任意维度，只需实现对应维度的边界框计算：

```cpp
template<size_t dim>
struct BoundingBox {
    // N 维 IOU 计算
    double calculateIOU(const BoundingBox& other) const {
        // 计算 N 维交集 / N 维并集
    }
};
```

## 算法流程

```
输入: 当前帧检测结果 D = {d1, d2, ..., dn}

1. 预测阶段
   对每个现有跟踪器 T:
       predicted = T.predict()  // 卡尔曼预测

2. 关联阶段
   计算预测框与检测框的 IOU 矩阵
   使用匈牙利算法求解最优匹配

   分类:
       - 匹配的 (T, D) 对
       - 未匹配的检测 (新目标)
       - 未匹配的跟踪 (丢失目标)

3. 更新阶段
   对匹配的 (T, D):
       T.update(D)  // 卡尔曼更新

   对未匹配的检测:
       创建新跟踪器

   对未匹配的跟踪:
       age += 1
       if age > max_age: 删除

4. 输出阶段
   返回命中次数 >= min_hits 的跟踪结果
```

## 参数调优

| 参数           | 调优建议                                     |
| -------------- | -------------------------------------------- |
| `min_hits`     | 增大可减少抖动目标，减小可更快响应新目标     |
| `max_age`      | 增大可处理更长的遮挡，减小可更快删除丢失目标 |
| `iouThreshold` | 增大可允许更大运动，减小可提高匹配精度       |

### RoboMaster 推荐配置

```cpp
// 装甲板跟踪 (高帧率，快速运动)
SORT<2> armor_tracker(2, 1, 0.2);  // 更小的 IOU 阈值

// 能量机关跟踪 (慢速运动)
SORT<2> buff_tracker(3, 3, 0.4);   // 更大的 max_age

// 多目标跟踪
SORT<2> multi_tracker(3, 1, 0.3);  // 平衡配置
```

## 依赖项

- OpenCV (用于卡尔曼滤波和矩阵运算)
- C++17

## 相关链接

- 原始 SORT 论文: [SIMPLE ONLINE AND REALTIME TRACKING](https://arxiv.org/abs/1602.00763)
- OpenCV 实现: [ifr-cv/opencv-SORT](https://github.com/ifr-cv/opencv-SORT)

## 注意事项

1. **运动假设**: SORT 假设目标做匀速线性运动，不适用于剧烈机动目标
2. **外观信息**: 纯几何匹配，不利用外观特征，ID 切换较频繁
3. **遮挡处理**: 遮挡超过 `max_age` 帧会丢失 ID
4. **性能**: 时间复杂度 O(N³)，N 为跟踪目标数，适合少量目标
