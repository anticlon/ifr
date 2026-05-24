# ifr_common

> IFR 实验室公共工具库

## 用途

本功能包不包含可执行节点，仅提供公共头文件、宏定义和工具类，供其他功能包使用。

## 核心组件

### 1. 宏定义 (macros.hpp)

#### 路径相关

| 宏                  | 描述                                                 |
| ------------------- | ---------------------------------------------------- |
| `IFR_ROS2_FILENAME` | 当前文件名（相对路径，如设置了 `IFR_ROS2_PKG_ROOT`） |
| `IFR_STRINGIFY(x)`  | 编译期宏转字符串                                     |
| `IFR_TOSTRING(x)`   | 编译期宏转字符串辅助宏                               |

#### 断言与错误处理

| 宏                      | 描述                               | 用法                                            |
| ----------------------- | ---------------------------------- | ----------------------------------------------- |
| `IFR_ASSERT_ERROR(msg)` | 抛出逻辑错误异常                   | `IFR_ASSERT_ERROR("Invalid value")`             |
| `IFR_NOTNULL(expr)`     | 断言非空（GCC/Clang 支持分支预测） | `auto ptr = IFR_NOTNULL(getPtr())`              |
| `IFR_ASSERT(expr, msg)` | 条件断言                           | `IFR_ASSERT(val > 0, "Value must be positive")` |
| `IFR_ASSERT_D(expr)`    | 条件断言（自动使用表达式作为消息） | `IFR_ASSERT_D(ptr != nullptr)`                  |

#### 类定义辅助宏

| 宏                       | 描述                                                      |
| ------------------------ | --------------------------------------------------------- |
| `IFR_CLS_NO_COPY_C(cls)` | 禁用复制构造函数和复制赋值运算符                          |
| `IFR_CLS_NO_MOVE_C(cls)` | 禁用移动构造函数和移动赋值运算符                          |
| `IFR_CLS_PTR(cls)`       | 定义智能指针类型别名 (`SharedPtr`, `UniquePtr`, `RawPtr`) |
| `IFR_CLS_NMNC_P(cls)`    | 组合宏：无复制、无移动、定义指针                          |

**使用示例:**

```cpp
class MyClass {
    IFR_CLS_NMNC_P(MyClass)  // 禁用复制/移动，定义指针类型
public:
    MyClass();
};

// 现在可以使用：
// MyClass::SharedPtr ptr = std::make_shared<MyClass>();
```

### 2. 输出重载 (outputs.hpp)

为标准 ROS 消息类型提供 `std::ostream` 输出重载，便于调试日志输出。

| 类型                                | 输出格式                                           |
| ----------------------------------- | -------------------------------------------------- |
| `geometry_msgs::msg::PoseStamped`   | `[frame_id, sec.nanosec; x, y, z; qx, qy, qz, qw]` |
| `builtin_interfaces::msg::Duration` | `sec.nanosec` (9位纳秒补零)                        |
| `builtin_interfaces::msg::Time`     | `sec.nanosec` (9位纳秒补零)                        |

**使用示例:**

```cpp
geometry_msgs::msg::PoseStamped pose;
RCLCPP_INFO_STREAM(logger, "Current pose: " << pose);
// 输出: Current pose: [map, 1234567890.123456789; 1.0, 2.0, 3.0; 0.0, 0.0, 0.0, 1.0]
```

### 3. CUDA 内存映射 (cuda_mem_mapper.hpp)

提供 CPU-GPU 统一内存管理工具，实现零拷贝 CUDA 数据传输。

#### MemMapPool 类

| 方法                                                                   | 描述                           |
| ---------------------------------------------------------------------- | ------------------------------ |
| `getDevicePointer(void* host_ptr, size_t size, bool readonly)`         | 获取主机内存对应的设备指针     |
| `malloc(void** cpu, void** gpu, size_t size)`                          | 分配 CPU/GPU 共享内存          |
| `malloc(cv::Mat& cpu, cv::cuda::GpuMat& gpu, cv::Size size, int type)` | 分配并关联 OpenCV CPU/GPU 矩阵 |
| `shareToGPU(const cv::Mat& cpu)`                                       | 将已分配的 CPU 矩阵共享到 GPU  |

**使用示例:**

```cpp
#include "ifr_common/cuda_mem_mapper.hpp"

ifr_common::MemMapPool pool(this->get_logger());

// 方法1: 分配共享内存
cv::Mat cpu_mat;
cv::cuda::GpuMat gpu_mat;
pool.malloc(cpu_mat, gpu_mat, cv::Size(1920, 1080), CV_8UC3);

// 方法2: 共享现有内存
cv::Mat existing = cv::imread("image.jpg");
cv::cuda::GpuMat gpu_shared = pool.shareToGPU(existing);
// 现在可以在 GPU 上直接访问 existing.data
```

### 4. 扩展类型 (ext_types.h)

编译期检测和类型定义：

| 宏/类型                     | 描述         |
| --------------------------- | ------------ |
| `__OS__`                    | 操作系统标识 |
| `__OS_Linux__`              | Linux 系统   |
| `__OS_Windows__`            | Windows 系统 |
| `__COMPILER__`              | 编译器标识   |
| `__COMPILER_GCC__`          | GCC 编译器   |
| `__COMPILER_CLANG__`        | Clang 编译器 |
| `__COMPILER_MSVC__`         | MSVC 编译器  |
| `LIKELY(x)` / `UNLIKELY(x)` | 分支预测提示 |

### 5. 扩展函数 (ext_funcs.h)

常用工具函数集合。

## 核心原则

### 1. 头文件库设计

本包完全采用头文件库设计，无需编译，直接包含即可使用：

```cmake
# 在其他包的 CMakeLists.txt 中
find_package(ifr_common REQUIRED)
ament_target_dependencies(your_target ifr_common)
```

### 2. 零开销抽象

所有工具类都遵循零开销原则，仅在 Debug 模式下启用额外检查。

### 3. 跨平台兼容

通过 `ext_types.h` 中的宏定义，自动适配不同编译器和操作系统。

## 依赖项

```xml
<depend>rclcpp</depend>
<depend>sensor_msgs</depend>
<depend>geometry_msgs</depend>
<depend>builtin_interfaces</depend>
```

## 使用方式

### CMakeLists.txt

```cmake
find_package(ifr_common REQUIRED)

ament_auto_add_library(my_node SHARED src/my_node.cpp)
ament_target_dependencies(my_node ifr_common)
```

### C++ 代码

```cpp
// 包含需要的头文件
#include "ifr_common/macros.hpp"
#include "ifr_common/outputs.hpp"
#include "ifr_common/cuda_mem_mapper.hpp"

// 使用宏定义
IFR_ASSERT(ptr != nullptr, "Pointer must not be null");

// 使用输出重载
RCLCPP_INFO_STREAM(logger, "Pose: " << pose_msg);

// 使用 CUDA 内存映射
ifr_common::MemMapPool pool(logger);
cv::cuda::GpuMat gpu = pool.shareToGPU(cpu_mat);
```

## 注意事项

1. **CUDA 依赖**: `cuda_mem_mapper.hpp` 需要 CUDA 开发环境，如果不使用 CUDA 可以单独包含其他头文件
2. **编译器支持**: 完整功能需要 GCC/Clang 或 MSVC 编译器支持
3. **Debug 模式**: 在 Debug 构建中会启用额外的运行时检查
