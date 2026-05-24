# camera_tools

> 相机数据处理工具库

## 用途

本功能包提供相机图像处理的公共工具类，简化相机数据消费者的开发。核心功能包括 Bayer 格式图像的订阅、处理、指针返还，以及相机参数的自动获取。

## 核心组件

### RawIO 类

`RawIO` 是处理 `ifr_interface/msg/BayerImage` 消息的核心工具类，封装了订阅、处理和指针返还的完整流程。

#### 类型定义

| 类型名            | 定义                                                        | 描述                   |
| ----------------- | ----------------------------------------------------------- | ---------------------- |
| `BackData`        | `ifr_interface::msg::CommonPtr`                             | 指针返还消息类型       |
| `BackFunc`        | `std::function<void()>`                                     | 返还函数类型           |
| `Img`             | `ifr_interface::msg::BayerImage`                            | 输入图像消息类型       |
| `HandlerFunc`     | `std::function<void(const Img::SharedPtr, const BackFunc)>` | 用户处理回调类型       |
| `CameraInfo`      | `sensor_msgs::msg::CameraInfo`                              | 相机参数消息类型       |
| `CameraMatrix`    | `cv::Matx33d`                                               | 相机内参矩阵类型 (3x3) |
| `CameraMatrixArr` | `std::array<double, 9>`                                     | 相机内参数组类型       |
| `DistCoeffs`      | `std::vector<double>`                                       | 畸变系数类型           |

#### 构造函数

```cpp
// 默认构造
RawIO();

// 带初始化构造
RawIO(rclcpp::Node* node, HandlerFunc func, std::string prefix = "/");
```

#### 方法

| 方法                                            | 返回类型                 | 描述                            |
| ----------------------------------------------- | ------------------------ | ------------------------------- |
| `init(rclcpp::Node*, HandlerFunc, std::string)` | `void`                   | 延时初始化                      |
| `reset()`                                       | `void`                   | 重置，取消订阅                  |
| `hasCameraInfo()`                               | `bool`                   | 是否已接收相机参数              |
| `cameraMatrix()`                                | `const CameraMatrix&`    | 获取相机内参矩阵 (cv::Matx33d)  |
| `cameraMatrixArr()`                             | `const CameraMatrixArr&` | 获取相机内参数组                |
| `distCoeffs()`                                  | `const DistCoeffs&`      | 获取畸变系数                    |
| `cameraInfo()`                                  | `const CameraInfo&`      | 获取完整相机参数消息            |
| `getMat(const Img::SharedPtr&)`                 | `cv::Mat`                | 将 BayerImage 转换为 OpenCV Mat |

## 接口

本功能包为**纯头文件库**，不提供 ROS2 节点、话题或服务。

## 核心原则

### 1. RAII 资源管理

`RawIO` 自动管理订阅和发布的生命周期：

```cpp
{
    camera_tools::RawIO raw_io(node, handler, "/camera/");
    // 使用 raw_io 处理图像...
} // 自动取消订阅，释放资源
```

### 2. 自动指针返还

处理完成后必须调用 `back()` 函数返还指针：

```cpp
void handler(const RawIO::Img::SharedPtr img, RawIO::BackFunc back) {
    // 处理图像...
    cv::Mat mat = RawIO::getMat(img);
    process(mat);

    // 必须返还指针，否则内存泄漏
    back();
}
```

> ⚠️ 如果不调用 `back()`，`RawIO` 会在析构时自动调用并输出警告。

### 3. 自动相机参数获取

`RawIO` 会自动订阅 `/image_bayer/camera_info` 获取相机参数，只需检查 `hasCameraInfo()` 即可：

```cpp
void handler(const RawIO::Img::SharedPtr img, RawIO::BackFunc back) {
    if (!raw_io.hasCameraInfo()) {
        RCLCPP_WARN(logger, "Camera info not ready");
        back();
        return;
    }

    // 使用相机参数
    cv::Matx33d K = raw_io.cameraMatrix();
    // ...
}
```

## 使用示例

### 完整示例

```cpp
#include "camera_tools/raw_io.hpp"
#include <opencv2/opencv.hpp>
#include <rclcpp/rclcpp.hpp>

class ImageProcessor : public rclcpp::Node {
    daheng_camera::RawIO raw_io_;

public:
    ImageProcessor() : Node("image_processor") {
        // 初始化 RawIO
        raw_io_.init(this,
            [this](const daheng_camera::RawIO::Img::SharedPtr img,
                   daheng_camera::RawIO::BackFunc back) {
                this->processImage(img, back);
            },
            "/camera/");
    }

private:
    void processImage(const daheng_camera::RawIO::Img::SharedPtr img,
                      daheng_camera::RawIO::BackFunc back) {
        // 检查相机参数
        if (!raw_io_.hasCameraInfo()) {
            RCLCPP_WARN(this->get_logger(), "Waiting for camera info...");
            back();
            return;
        }

        // 获取 Bayer 格式图像
        cv::Mat bayer = daheng_camera::RawIO::getMat(img);

        // 转换为 BGR
        cv::Mat bgr;
        cv::cvtColor(bayer, bgr, cv::COLOR_BayerBG2BGR);

        // 处理图像...

        // 返还指针
        back();
    }
};
```

### 类成员方式使用

```cpp
#include "img_saver/img_saver.hpp"
#include <camera_tools/raw_io.hpp>

namespace img_saver {
    class ImageSaver : public rclcpp::Node {
        using ImgIO = daheng_camera::RawIO;
        ImgIO imgio;  // 类成员

    public:
        ImageSaver(const rclcpp::NodeOptions& opt = rclcpp::NodeOptions())
            : Node("image_saver", opt) {
            // 在构造函数中初始化
            imgio.init(this,
                std::bind(&ImageSaver::image_input, this,
                         std::placeholders::_1, std::placeholders::_2));
        }

    private:
        void image_input(const ImgIO::Img::SharedPtr msg, ImgIO::BackFunc back) {
            cv::Mat colorImage;
            cv::cvtColor(ImgIO::getMat(msg), colorImage, cv::COLOR_BayerBG2BGR);
            cv::imwrite("image.png", colorImage);
            back();
        }
    };
}
```

## 依赖项

```xml
<depend>rclcpp</depend>
<depend>sensor_msgs</depend>
<depend>ifr_interface</depend>
<depend>camera_info_manager</depend>
```

## 配套话题约定

`RawIO` 使用以下话题名称（可通过 `prefix` 参数修改前缀）：

| 话题                              | 消息类型                       | 方向 | 描述               |
| --------------------------------- | ------------------------------ | ---- | ------------------ |
| `<prefix>image_bayer/image`       | `ifr_interface/msg/BayerImage` | Sub  | Bayer 格式图像输入 |
| `<prefix>image_bayer/return_ptr`  | `ifr_interface/msg/CommonPtr`  | Pub  | 指针返还           |
| `<prefix>image_bayer/camera_info` | `sensor_msgs/msg/CameraInfo`   | Sub  | 相机参数           |

## 注意事项

1. **进程限制**: `RawIO` 依赖 `BayerImage` 的零拷贝机制，必须在同一进程内使用
2. **线程安全**: 处理回调在 ROS spinner 线程中执行，注意线程安全
3. **指针返还**: 必须在处理完成后调用 `back()`，否则会造成内存泄漏
4. **参数等待**: 首次使用时应等待 `hasCameraInfo()` 返回 true
