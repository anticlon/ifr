#include "haikang_camera/camera.hpp"
#include "Haikang/CameraParams.h"
#include "Haikang/MvCameraControl.h"
#include "Haikang/MvErrorDefine.h"
#include "Haikang/MvObsoleteInterfaces.h"
#include "haikang_camera/macro.hpp"
#include "ifr_watcher/cpu_watcher.hpp"

// ROS
#include <camera_info_manager/camera_info_manager.hpp>
#include <chrono>
#include <image_transport/image_transport.hpp>
#include <rclcpp/logger.hpp>
#include <rclcpp/logging.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp/utilities.hpp>
#include <sensor_msgs/image_encodings.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/image.hpp>

#include <iostream>

namespace haikang_camera {
    using std::placeholders::_1;

    void HikCameraNode::initCamera() {
        RCLCPP_INFO(this->get_logger(), "Starting Init HikCamera!");

        MV_CC_DEVICE_INFO_LIST device_list;
        // enum device
        nRet = MV_CC_EnumDevices(MV_USB_DEVICE, &device_list);
        RCLCPP_INFO(this->get_logger(), "Found camera count = %d", device_list.nDeviceNum);
        // no camera situation
        if ((nRet != MV_OK) || (device_list.nDeviceNum <= 0)) {
            logMvStatus(logger_, "无法找到任何Camera", nRet, true, true);
        }

        IFR_MV_CHECK_E(MV_CC_CreateHandle(&camera_handle_, device_list.pDeviceInfo[0]));

        IFR_MV_CHECK_E(MV_CC_OpenDevice(camera_handle_));

        IFR_MV_CHECK_E(MV_CC_SetEnumValue(camera_handle_, "ExposureAuto", MV_EXPOSURE_AUTO_MODE_OFF));// 关闭自动曝光
        IFR_MV_CHECK_E(MV_CC_SetBoolValue(camera_handle_, "AcquisitionFrameRateEnable", true));       //启动帧率控制
        MV_CC_SetEnumValue(camera_handle_, "BalanceWhiteAuto", MV_BALANCEWHITE_AUTO_CONTINUOUS);
        MV_CC_SetImageNodeNum(camera_handle_, 100);
        MV_CC_SetGrabStrategy(camera_handle_, MV_GrabStrategy_LatestImages);
        init_params();

        // Load camera info
        camera_name_ = this->declare_parameter("camera_name", "hki_camera");
        camera_info_manager_ = std::make_unique<camera_info_manager::CameraInfoManager>(this, camera_name_);
        auto camera_info_url = this->declare_parameter("camera_info_url", "package://haikang_camera/config/camera_info.yaml");
        if (camera_info_manager_->validateURL(camera_info_url)) {
            camera_info_manager_->loadCameraInfo(camera_info_url);
            camera_info_msg_ = camera_info_manager_->getCameraInfo();
        } else {
            RCLCPP_WARN(this->get_logger(), "Invalid camera info URL: %s", camera_info_url.c_str());
        }

        // Get camera infomation
        IFR_MV_CHECK_E(MV_CC_GetImageInfo(camera_handle_, &img_info_));
        image_msg_.data.reserve(img_info_.nHeightMax * img_info_.nWidthMax * 3);

        // Init convert param
        convert_param_.nWidth = img_info_.nWidthValue;
        convert_param_.nHeight = img_info_.nHeightValue;
        convert_param_.enDstPixelType = PixelType_Gvsp_RGB8_Packed;
        startCamera();
        this->need_run = true;
        capture_thread_ = std::thread{
                [this]() {
                    //ifr_watcher::cpu::RegisterClient cpu_watcher{"capture", this};
                    MV_FRAME_OUT out_frame;
                    RCLCPP_INFO(this->get_logger(), "Publishing image!");
                    image_bayer_msg_.header.frame_id = image_msg_.header.frame_id = "camera_optical_frame";
                    image_msg_.encoding = "rgb8";
                    auto lst = std::chrono::high_resolution_clock::now();
                    while (rclcpp::ok() && this->need_run) {
                        auto status = MV_CC_GetImageBuffer(camera_handle_, &out_frame, 1000);
                        if (status != MV_OK) continue;
                        image_bayer_msg_.header.stamp = this->now();
                        if (status == MV_OK) {
                            auto bc = publisher_bayer->get_subscription_count();
                            if (bc > 0) {
                                //直接发布原始图像
                                camera_info_msg_.header = image_bayer_msg_.header;
                                uint64_t timestamp = ((uint64_t) out_frame.stFrameInfo.nDevTimeStampHigh << 32) | (uint64_t) out_frame.stFrameInfo.nDevTimeStampLow;
                                image_bayer_msg_.ctime = timestamp;
                                image_bayer_msg_.height = out_frame.stFrameInfo.nHeight;
                                image_bayer_msg_.width = out_frame.stFrameInfo.nWidth;
                                image_bayer_msg_.data = reinterpret_cast<uint64_t>(out_frame.pBufAddr);
                                publisher_bayer->publish(image_bayer_msg_);
                                publisher_info->publish(camera_info_msg_);
                                mem_manager.addMem(&out_frame, static_cast<int>(bc));
                            }


                            //将bayerRG格式转换成RGB格式
                            auto now = std::chrono::high_resolution_clock::now();
                            if ((now - lst) > std::chrono::milliseconds(500) && camera_pub_.getNumSubscribers() > 0) {
                                lst = now;

                                // 更新尺寸（必须）
                                image_msg_.height = out_frame.stFrameInfo.nHeight;
                                image_msg_.width = out_frame.stFrameInfo.nWidth;
                                image_msg_.step = image_msg_.width * 3;

                                //  先分配内存，必须在 Convert 之前
                                image_msg_.data.resize(image_msg_.height * image_msg_.step);

                                convert_param_.pDstBuffer = image_msg_.data.data();
                                convert_param_.nDstBufferSize = image_msg_.data.size();
                                convert_param_.pSrcData = out_frame.pBufAddr;
                                convert_param_.nSrcDataLen = out_frame.stFrameInfo.nFrameLen;
                                convert_param_.enSrcPixelType = out_frame.stFrameInfo.enPixelType;

                                IFR_MV_CHECK_E(MV_CC_ConvertPixelType(camera_handle_, &convert_param_));

                                image_msg_.header.stamp = this->now();
                                camera_info_msg_.header = image_msg_.header;
                                camera_pub_.publish(image_msg_, camera_info_msg_);
                            }


                            //IFR_MV_CHECK_E(MV_CC_FreeImageBuffer(camera_handle_, &out_frame));
                            fail_conut_ = 0;
                        } else {
                            RCLCPP_WARN(this->get_logger(), "Get buffer failed! nRet: [%x]", nRet);
                            IFR_MV_CHECK_E(MV_CC_StopGrabbing(camera_handle_));
                            IFR_MV_CHECK_E(MV_CC_StartGrabbing(camera_handle_));
                            fail_conut_++;
                        }

                        if (fail_conut_ > 5) {
                            RCLCPP_FATAL(this->get_logger(), "Camera failed!");
                            rclcpp::shutdown();
                        }
                    }
                }};
    }
    //停止采集
    void HikCameraNode::stopCamera() {

        if (camera_handle_) {
            RCLCPP_INFO(this->get_logger(), "Stoping Camera...");
            IFR_MV_CHECK_E(MV_CC_StopGrabbing(camera_handle_));
            RCLCPP_INFO(this->get_logger(), "Success Stoping Camera...");
        }
    }

    void HikCameraNode::startCamera() {
        RCLCPP_INFO(this->get_logger(), "Starting Camera...");

        IFR_MV_CHECK_E(MV_CC_StartGrabbing(camera_handle_));

        RCLCPP_INFO(this->get_logger(), "%s Start Camera",
                    nRet == MV_OK ? "Success" : "Failed");
    }

    //关闭相机
    void HikCameraNode::closeCamera() {
        if (camera_handle_) {
            RCLCPP_INFO(this->get_logger(), "Closing Camera...");
            IFR_MV_CHECK_E(MV_CC_CloseDevice(camera_handle_));
            IFR_MV_CHECK_E(MV_CC_DestroyHandle(camera_handle_));
            RCLCPP_INFO(this->get_logger(), "Success Closing Camera...");
        }
    }
    //初始化相机参数
    void HikCameraNode::init_params() {

///初始化简单参数
#define INIT_PARAM_MV(name, val, desc)                    \
    do {                                                  \
        rcl_interfaces::msg::ParameterDescriptor desc_{}; \
        desc_.description = desc;                         \
        this->declare_parameter(name, val, desc_);        \
        init_update(name);                                \
    } while (0)

        std::function<void(std::string)> init_update = [this](const std::string &name) {
            rcl_interfaces::msg::SetParametersResult result;
            result.successful = true;
            auto param = this->get_parameter(name);
            parameterCallback(param, result);
            if (result.successful)
                RCLCPP_DEBUG(logger_, "Successfully initialized parameters: %s = %s",
                             name.c_str(), param.value_to_string().c_str());
            else
                RCLCPP_WARN(logger_, "Unable to initialize parameters: %s = %s, because: %s",
                            name.c_str(), param.value_to_string().c_str(), result.reason.c_str());
        };
        INIT_PARAM_MV("exposure_time", 5000.0, "曝光时间(ns)");
        INIT_PARAM_MV("fps", 100.0, "采集帧率(s)");
        INIT_PARAM_MV("analog_gain", 10.0, "相机增益");
        INIT_PARAM_MV("autobalance", true, "自动白平衡");
        if (!autobalance) {
            INIT_PARAM_MV("rgb_balance.r", 1000.0000, "红色通道增益");
            INIT_PARAM_MV("rgb_balance.g", 1000.0000, "绿色通道增益");
            INIT_PARAM_MV("rgb_balance.b", 1000.0000, "蓝色通道增益");
        }

    }// namespace haikang_camera

    //设置相机参数回调
    void HikCameraNode::parameterCallback(const rclcpp::Parameter &param, rcl_interfaces::msg::SetParametersResult &result) {
        // rcl_interfaces::msg::ParameterDescriptor param_desc;
        // MVCC_FLOATVALUE f_value;
        // param_desc.integer_range.resize(1);
        // param_desc.integer_range[0].step = 1;
#define IFR_MV_SET(expr)                                               \
    do {                                                               \
        auto status = expr;                                            \
        if (status != MV_OK) {                                         \
            result.successful = false;                                 \
            result.reason = (#expr " = ") + MV_STATUStoString(status); \
            logMvStatus(logger_, #expr, status, false, true);          \
        }                                                              \
    } while (0)

        const auto &name = param.get_name();
        if (name == "fps") {
            IFR_MV_SET(MV_CC_SetFloatValue(camera_handle_, "AcquisitionFrameRate", param.as_double()));
        } else if (name == "exposure_time") {
            IFR_MV_SET(MV_CC_SetFloatValue(camera_handle_, "ExposureTime", param.as_double()));
        } else if (name == "analog_gain") {
            IFR_MV_SET(MV_CC_SetFloatValue(camera_handle_, "Gain", param.as_double()));
        } else if (name == "autobalance" && param.as_bool() == false) {
            //   IFR_MV_SET(MV_CC_SetEnumValue(camera_handle_, "BalanceWhiteAuto", MV_BALANCEWHITE_AUTO_CONTINUOUS));
            autobalance = false;
        } else if (name == "rgb_balance.r") {
            IFR_MV_SET(MV_CC_SetBalanceRatioRed(camera_handle_, param.as_double()));
        } else if (name == "rgb_balance.g") {
            IFR_MV_SET(MV_CC_SetBalanceRatioGreen(camera_handle_, param.as_double()));
        } else if (name == "rgb_balance.b") {
            IFR_MV_SET(MV_CC_SetBalanceRatioBlue(camera_handle_, param.as_double()));
        }

        // MV_CC_SetEnumValue(camera_handle_, "BalanceRatioSelector", 0);// Red


        // //MV_CC_SetEnumValue(camera_handle_, "BalanceRatioSelector", 1);// Green


        // //MV_CC_SetEnumValue(camera_handle_, "BalanceRatioSelector", 2);// Blue
    }

    void HikCameraNode::BufReleaseCallback(MV_FRAME_OUT *ptr) {
        MV_CC_FreeImageBuffer(camera_handle_, ptr);
    }

    void HikCameraNode::return_ptr_callback(const ifr_interface::msg::CommonPtr::SharedPtr msg) {
        mem_manager.returnMem(reinterpret_cast<MV_FRAME_OUT *>(msg->ptr));
    }


    HikCameraNode::HikCameraNode(const rclcpp::NodeOptions &options)
        : Node("camera", options), logger_(this->get_logger()), mem_manager(std::bind(&HikCameraNode::BufReleaseCallback, this, _1)) {
        rclcpp::on_shutdown([this]() {
            RCLCPP_INFO(this->get_logger(), "Shutdown callback triggered, closing camera");
            stopCamera();
            closeCamera();
        });


        bool use_sensor_data_qos = this->declare_parameter("use_sensor_data_qos", true);
        auto qos = use_sensor_data_qos ? rmw_qos_profile_sensor_data
                                       : rmw_qos_profile_default;
        camera_pub_ = image_transport::create_camera_publisher(this, "/camera/image_raw", qos);
        publisher_bayer = this->create_publisher<ifr_interface::msg::BayerImage>("/image_bayer/image", rclcpp::QoS(rclcpp::KeepLast(5)).best_effort());// 尽力而为（允许丢帧）.durability_volatile());// 不持久化);
        publisher_info = this->create_publisher<sensor_msgs::msg::CameraInfo>("/image_bayer/camera_info", 1);
        camera_info_manager_ = std::make_unique<camera_info_manager::CameraInfoManager>(this, camera_name_);
        subscription_return_ptr = this->create_subscription<ifr_interface::msg::CommonPtr>("/image_bayer/return_ptr", rclcpp::QoS(rclcpp::KeepAll()), std::bind(&HikCameraNode::return_ptr_callback, this, _1));
        initCamera();
    }

}// namespace haikang_camera


#include "rclcpp_components/register_node_macro.hpp"
RCLCPP_COMPONENTS_REGISTER_NODE(haikang_camera::HikCameraNode)