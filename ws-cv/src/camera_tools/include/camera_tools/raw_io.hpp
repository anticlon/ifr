#ifndef IFR_ROS2_CV__PACKAGE_CAMERA_TOOLS__RAW_IO__HPP
#define IFR_ROS2_CV__PACKAGE_CAMERA_TOOLS__RAW_IO__HPP
#include <ifr_interface/msg/detail/bayer_image__struct.hpp>
#include <ifr_interface/msg/detail/common_ptr__struct.hpp>
#include <opencv2/core/mat.hpp>
#include <opencv2/core/matx.hpp>
#include <optional>
#include <rclcpp/logging.hpp>
#include <rclcpp/node.hpp>
#include <rclcpp/publisher.hpp>
#include <rclcpp/subscription.hpp>
#include <sensor_msgs/msg/detail/camera_info__struct.hpp>
namespace daheng_camera {
    /// @brief 提供相机使用端的简化接口
    /// @details 提供监听图像输入、缓冲返还、参数监听等功能
    class RawIO {
    public:
        using BackData = ifr_interface::msg::CommonPtr;//使用完毕归还的数据类型
        using BackFunc = std::function<void()>;        //使用完毕归还方法类型

        using Img = ifr_interface::msg::BayerImage;//输入数据类型
        //用户处理器
        using HandlerFunc = std::function<void(const Img::SharedPtr, const BackFunc)>;


        using CameraInfo = sensor_msgs::msg::CameraInfo;

        using CameraMatrix = cv::Matx33d;           //相机内参矩阵类型
        using CameraMatrixArr = CameraInfo::_k_type;//相机内参矩阵类型
        using DistCoeffs = CameraInfo::_d_type;     //相机畸变矫正类型

    public:
        RawIO() = default;
        RawIO(rclcpp::Node *node, HandlerFunc func, std::string prefix = "/") {
            init(std::move(node), std::move(func), std::move(prefix));
        }
        /// @brief 延时初始化
        /// @param node 依附的节点
        /// @param func 图像处理方法
        /// @param prefix 监听topic前缀
        void init(rclcpp::Node *node, HandlerFunc func, std::string prefix = "/") {
            this->logger = node->get_logger();
            this->func = std::move(func);


            data_in = node->create_subscription<Img>(
                    prefix + "image_bayer/image", rclcpp::SensorDataQoS(),
                    [this](const Img::SharedPtr data) {
                        auto called = false;
                        auto ptr = data->data;
                        BackFunc back = [this, &called, ptr]() {
                            if (called) {
                                RCLCPP_ERROR_STREAM(*logger, "RawIO BackFunc is called repeatedly! " << ptr);
                                return;
                            }

                            data_back->publish(BackData{}.set__ptr(ptr));
                            called = true;
                        };
                        this->func(data, back);
                        if (!called) {
                            RCLCPP_ERROR_STREAM(*logger, "Img Handler not call RawIO BackFunc! " << ptr);
                            back();
                        }
                    });


            data_back = node->create_publisher<BackData>(prefix + "image_bayer/return_ptr", 10);


            sub_cam_info = node->create_subscription<CameraInfo>(
                    prefix + "image_bayer/camera_info", rclcpp::SensorDataQoS(),
                    [this](const CameraInfo::SharedPtr cam) {
                        RCLCPP_INFO(*logger, "Received camera infos");
                        cameraMatrix_ = cv::Mat(3, 3, CV_64F, const_cast<double *>(cam->k.data())).clone();
                        cameraInfo_ = *cam;
                        sub_cam_info.reset();
                    });
        }

        /// @brief 重置
        void reset() {
            data_in.reset();
            data_back.reset();
            sub_cam_info.reset();
        }


        /// @brief 是否接收到了相机参数
        [[nodiscard]] inline bool hasCameraInfo() const { return !sub_cam_info && cameraInfo_.has_value(); }
        /// @brief 相机内参矩阵
        [[nodiscard]] inline const CameraMatrix &cameraMatrix() const { return *cameraMatrix_; }
        /// @brief 相机内参矩阵
        [[nodiscard]] inline const CameraMatrixArr &cameraMatrixArr() const { return cameraInfo_->k; }
        /// @brief 相机畸变矫正
        [[nodiscard]] inline const DistCoeffs &distCoeffs() const { return cameraInfo_->d; }
        /// @brief 原始的相机参数
        [[nodiscard]] inline const CameraInfo &cameraInfo() const { return *cameraInfo_; }

        static cv::Mat getMat(const Img::SharedPtr &img) {
            return cv::Mat(img->height, img->width, CV_8UC1, reinterpret_cast<void *>(img->data));
        }

    private:
        std::optional<rclcpp::Logger> logger;
        rclcpp::Subscription<Img>::SharedPtr data_in;
        rclcpp::Publisher<BackData>::SharedPtr data_back;
        rclcpp::Subscription<CameraInfo>::SharedPtr sub_cam_info;///< 相机参数
        HandlerFunc func;
        std::optional<CameraInfo> cameraInfo_;
        std::optional<CameraMatrix> cameraMatrix_;
    };

}// namespace daheng_camera
#endif// IFR_ROS2_CV__PACKAGE_CAMERA_TOOLS__RAW_IO__HPP
