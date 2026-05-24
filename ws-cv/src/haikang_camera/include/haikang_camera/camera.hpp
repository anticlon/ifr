#ifndef IFR_ROS2_CV__PACKAGE_HAIKANG_CAMERA__CAMERA__HPP
#define IFR_ROS2_CV__PACKAGE_HAIKANG_CAMERA__CAMERA__HPP
#include "Haikang/MvCameraControl.h"
#include "camera_info_manager/camera_info_manager.hpp"
#include "ifr_interface/msg/bayer_image.hpp"
#include "ifr_interface/msg/common_ptr.hpp"
#include "image_transport/image_transport.hpp"
#include "rclcpp/logging.hpp"
#include "rclcpp/node.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/camera_info.hpp"
#include "sensor_msgs/msg/image.hpp"
#include "std_srvs/srv/set_bool.hpp"
#include <cstdint>
#include <functional>
#include <haikang_camera/mem_manager.h>
#include <limits>
#include <memory>
#include <std_srvs/srv/detail/set_bool__struct.hpp>

namespace haikang_camera {

    class HikCameraNode : public rclcpp::Node {

    public:
        explicit HikCameraNode(const rclcpp::NodeOptions &options);
        ~HikCameraNode() override {
            this->need_run = false;
            if (capture_thread_.joinable()) {
                capture_thread_.join();
            }
            stopCamera();
            closeCamera();
        };

    private:
        rclcpp::Logger logger_;
        bool autobalance = true;
        MemManager<MV_FRAME_OUT *> mem_manager;

    private:
        void init_params();
        // rcl_interfaces::msg::SetParametersResult parametersCallback(); //动态调参
        void initCamera();

        void parameterCallback(const rclcpp::Parameter &param, rcl_interfaces::msg::SetParametersResult &result);

        void startCamera();

        void stopCamera();

        void closeCamera();

        /// @brief 指针释放订阅回调
        void return_ptr_callback(const ifr_interface::msg::CommonPtr::SharedPtr msg);

        /// @brief 指针释放
        void BufReleaseCallback(MV_FRAME_OUT *ptr);

    private:
        sensor_msgs::msg::Image image_msg_;             // RGB格式图片
        ifr_interface::msg::BayerImage image_bayer_msg_;// bayerRB格式图片

        image_transport::CameraPublisher camera_pub_;                                          // image and camera info publisher
        rclcpp::Publisher<ifr_interface::msg::BayerImage>::SharedPtr publisher_bayer;          ///< Bayer图片
        rclcpp::Publisher<sensor_msgs::msg::CameraInfo>::SharedPtr publisher_info;             ///<相机参数
        rclcpp::Subscription<ifr_interface::msg::CommonPtr>::SharedPtr subscription_return_ptr;///<Bayer指针归还

        // camera result and info
        int nRet = MV_OK;
        void *camera_handle_ = NULL;  // camera handle
        MV_IMAGE_BASIC_INFO img_info_;// currently original data
        MV_CC_PIXEL_CONVERT_PARAM convert_param_;
        std::string camera_name_;// camera name
        std::unique_ptr<camera_info_manager::CameraInfoManager> camera_info_manager_;
        sensor_msgs::msg::CameraInfo camera_info_msg_;

        // C++ tem param
        int fail_conut_ = 0;
        std::thread capture_thread_;
        bool need_run = false;
        // OnSetParametersCallbackHandle::SharedPtr params_callback_handle_; //
    };

}// namespace haikang_camera
#endif