/**
 * @file rm_buff_node.cpp
 * @brief 神符（能量机关）识别ROS2节点
 * @author 基于华南虎战队algo_rm_buff算法重构
 * @date 2025-04-19
 */

#include <ifr_interface/msg/detail/bayer_image__struct.hpp>
#include <ifr_interface/msg/detail/team__struct.hpp>
#include <rclcpp/logging.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_components/register_node_macro.hpp>
#include <rm_interface/msg/detail/aim_type__struct.hpp>
#include <rm_interface/msg/detail/buff_data__struct.hpp>
#include <rm_interface/msg/detail/rune_diagnostics__struct.hpp>

#include <visualization_msgs/msg/marker.hpp>
#include <visualization_msgs/msg/marker_array.hpp>

#include <rmw/types.h>

#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <geometry_msgs/msg/point.hpp>
#include <std_msgs/msg/header.hpp>
#include <tf2/LinearMath/Matrix3x3.h>
#include <tf2/LinearMath/Quaternion.h>

#include <foxglove_msgs/msg/image_annotations.hpp>
#include <foxglove_msgs/msg/circle_annotation.hpp>
#include <foxglove_msgs/msg/points_annotation.hpp>
#include <foxglove_msgs/msg/text_annotation.hpp>
#include <foxglove_msgs/msg/point2.hpp>
#include <foxglove_msgs/msg/color.hpp>

#include "ifr_common/defs.h"

#include <cv_bridge/cv_bridge.h>
#include <image_transport/image_transport.hpp>

#include <opencv2/opencv.hpp>
#include <opencv2/core.hpp>


#include "rm_buff/detector/rune_detector.h"
#include "rm_buff/detector/detector_input.h"
#include "rm_buff/detector/detector_output.h"
#include "rm_buff/feature/rune_group.h"
#include "rm_buff/feature/rune_center.h"
#include "rm_buff/feature/rune_target.h"
#include "rm_buff/feature/rune_fan.h"
#include "rm_buff/math/pose_node.hpp"
#include "rm_buff/core/type_expansion.hpp"
#include "rm_buff/dataio/dataio.h"
#include "rm_buff/camera/camera_param.h"

#include <memory>
#include <vector>
#include <string>
#include <cmath>
#include <atomic>

// 全局 logger 与 clock 定义（供 rm_buff 所有模块使用）
rclcpp::Logger g_rm_buff_logger = rclcpp::get_logger("rm_buff");
rclcpp::Clock::SharedPtr g_rm_buff_clock = std::make_shared<rclcpp::Clock>(RCL_ROS_TIME);

namespace rm_buff
{

/**
 * @brief 神符识别ROS2节点
 */
class RuneBuffNode : public rclcpp::Node
{
public:
    explicit RuneBuffNode(const rclcpp::NodeOptions &options = rclcpp::NodeOptions())
        : Node("rm_buff_node", options),
          detector_(std::make_unique<RuneDetector>()),
          target_color_(PixChannel::RED),
          color_thresh_(160),
          debug_show_(false),
          has_camera_info_(false),
          has_gyro_data_(false),
          use_bayer_image_(true),
          self_team_(ifr_interface::defs::Team::RED),
          debug_image_interval_ms_(500),
          diagnostics_interval_ms_(100),
          last_debug_image_time_(this->now()),
          last_annotations_time_(this->now()),
          last_diagnostics_time_(this->now())
    {
        RCLCPP_INFO(this->get_logger(), "Initializing RuneBuff Node...");

        // 声明和获取参数
        declareParameters();

        // 创建订阅者 - BayerImage
        image_sub_ = this->create_subscription<ifr_interface::msg::BayerImage>(
            "/image_bayer/image", rclcpp::SensorDataQoS(),
            std::bind(&RuneBuffNode::bayerImageCallback, this, std::placeholders::_1));

        // 保留原始sensor_msgs::Image订阅作为备选
        image_raw_sub_ = this->create_subscription<sensor_msgs::msg::Image>(
            "/camera/image_raw", rclcpp::SensorDataQoS(),
            std::bind(&RuneBuffNode::imageCallback, this, std::placeholders::_1));

        camera_info_sub_ = this->create_subscription<sensor_msgs::msg::CameraInfo>(
            "/camera/camera_info", rclcpp::SensorDataQoS(),
            std::bind(&RuneBuffNode::cameraInfoCallback, this, std::placeholders::_1));

        // 创建IMU订阅者
        gyro_sub_ = this->create_subscription<sensor_msgs::msg::Imu>(
            "/imu/data", rclcpp::SensorDataQoS(),
            std::bind(&RuneBuffNode::gyroCallback, this, std::placeholders::_1));

        // 创建队伍颜色订阅者
        self_team_sub_ = this->create_subscription<ifr_interface::msg::Team>(
            "/rm/self_team", rclcpp::SensorDataQoS(),
            std::bind(&RuneBuffNode::selfTeamCallback, this, std::placeholders::_1));

        // 创建aim_type订阅者
        aim_type_sub_ = this->create_subscription<rm_interface::msg::AimType>(
            "/rm/aim_type", rclcpp::SensorDataQoS(),
            std::bind(&RuneBuffNode::aimTypeCallback, this, std::placeholders::_1));

        // 创建发布者 - 输出能量机关目标数据
        buff_data_pub_ = this->create_publisher<rm_interface::msg::BuffData>(
            "/rm/buff/predictData", rclcpp::SensorDataQoS());

        // 创建诊断信息发布者（始终可用，用于外部监控）
        diagnostics_pub_ = this->create_publisher<rm_interface::msg::RuneDiagnostics>(
            "/rm_buff/debug/diagnostics", rclcpp::SensorDataQoS());

        // 创建调试图像发布者（仅在debug_show_为true时）
        if (debug_show_) {
            debug_binary_pub_ = image_transport::create_publisher(
                this, "/rm_buff/debug/image/binary", rmw_qos_profile_default);
            debug_detected_pub_ = image_transport::create_publisher(
                this, "/rm_buff/debug/image/detected", rmw_qos_profile_default);

            // 创建Foxglove调试图像标注发布者
            debug_annotations_pub_ = this->create_publisher<foxglove_msgs::msg::ImageAnnotations>(
                "/rm_buff/debug/annotations", rclcpp::SensorDataQoS());

            // 创建原始检测结果调试图像标注发布者
            debug_raw_detections_pub_ = this->create_publisher<foxglove_msgs::msg::ImageAnnotations>(
                "/rm_buff/debug/raw_detections", rclcpp::SensorDataQoS());

            // 创建3D Marker发布者
            debug_marker_pub_ = this->create_publisher<visualization_msgs::msg::MarkerArray>(
                "/rm_buff/debug/markers", rclcpp::SensorDataQoS());

            RCLCPP_INFO(this->get_logger(), "Debug publishers created");
        }

        RCLCPP_INFO(this->get_logger(), "RuneBuff Node initialized successfully");
        RCLCPP_INFO(this->get_logger(), "Image source: %s", use_bayer_image_ ? "BayerImage" : "sensor_msgs/Image");
    }

    ~RuneBuffNode() = default;

private:
    /**
     * @brief 声明和获取ROS2参数
     */
    void declareParameters()
    {
        // 调试显示
        debug_show_ = this->declare_parameter<bool>("debug_show", false);

        // 调试图像发送间隔（毫秒）
        debug_image_interval_ms_ = this->declare_parameter<int>("debug_image_interval_ms", 500);
        
        // 诊断信息发布间隔（毫秒）
        diagnostics_interval_ms_ = this->declare_parameter<int>("diagnostics_interval_ms", 100);

        RCLCPP_INFO(this->get_logger(), 
            "Parameters - color_thresh: %d, debug_show: %s, debug_image_interval_ms: %d, diagnostics_interval_ms: %d",
            color_thresh_, 
            debug_show_ ? "true" : "false",
            debug_image_interval_ms_,
            diagnostics_interval_ms_);
    }

    /**
     * @brief aim_type回调 - 根据瞄准模式决定是否处理图像
     */
    void aimTypeCallback(const rm_interface::msg::AimType::SharedPtr msg)
    {
        current_aim_type_ = msg->type;
        bool should_run = (current_aim_type_.load() == 1);
        RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 1000,
            "Received aim_type: %d, can_run: %s (0=armor, 1=rune)",
            current_aim_type_.load(), should_run ? "true" : "false");
    }

    /**
     * @brief 队伍颜色回调 - 根据己方队伍设置目标颜色
     */
    void selfTeamCallback(const ifr_interface::msg::Team::SharedPtr msg)
    {
        const auto team = ifr_interface::defs::toTeam(msg);
        if (team == self_team_) return;
        self_team_ = team;

        // 己方队伍颜色 != 目标颜色
        // 如果己方是BLUE，目标是RED；如果己方是RED，目标是BLUE

        if (self_team_ == ifr_interface::defs::Team::RED) {
            target_color_ = PixChannel::RED;
        } else {
            target_color_ = PixChannel::BLUE;
        }
        
        
        RCLCPP_INFO(this->get_logger(), 
            "Self team: %s, Target color: %s",
            self_team_ == ifr_interface::defs::Team::BLUE ? "BLUE" : "RED",
            target_color_ == PixChannel::RED ? "RED" : "BLUE");
    }

    /**
     * @brief IMU数据回调 - 保存陀螺仪数据
     */
    void gyroCallback(const sensor_msgs::msg::Imu::SharedPtr msg)
    {
        // 从四元数提取欧拉角 (yaw, pitch, roll)
        double x = msg->orientation.x;
        double y = msg->orientation.y;
        double z = msg->orientation.z;
        double w = msg->orientation.w;

        // 四元数转欧拉角 (ZYX顺序: yaw-pitch-roll)
        // yaw (偏航角)
        double sinr_cosp = 2.0 * (w * z + x * y);
        double cosr_cosp = 1.0 - 2.0 * (y * y + z * z);
        latest_gyro_data_.rotation.yaw = static_cast<float>(std::atan2(sinr_cosp, cosr_cosp));

        // pitch (俯仰角)
        double sinp = 2.0 * (w * y - z * x);
        if (std::abs(sinp) >= 1.0)
            latest_gyro_data_.rotation.pitch = static_cast<float>(std::copysign(M_PI / 2.0, sinp));
        else
            latest_gyro_data_.rotation.pitch = static_cast<float>(std::asin(sinp));

        // roll (滚转角)
        double siny_cosp = 2.0 * (w * x + y * z);
        double cosy_cosp = 1.0 - 2.0 * (x * x + y * y);
        latest_gyro_data_.rotation.roll = static_cast<float>(std::atan2(siny_cosp, cosy_cosp));

        // 保存角速度
        latest_gyro_data_.rotation.yaw_speed = static_cast<float>(msg->angular_velocity.z);
        latest_gyro_data_.rotation.pitch_speed = static_cast<float>(msg->angular_velocity.y);
        latest_gyro_data_.rotation.roll_speed = static_cast<float>(msg->angular_velocity.x);

        has_gyro_data_ = true;
    }


    void cameraInfoCallback(const sensor_msgs::msg::CameraInfo::SharedPtr msg)
    {
        if (has_camera_info_) return;

        // 提取相机内参
        camera_matrix_ = cv::Mat(3, 3, CV_64F, const_cast<double*>(msg->k.data())).clone();
        dist_coeffs_ = cv::Mat(msg->d.size(), 1, CV_64F, const_cast<double*>(msg->d.data())).clone();

        // 设置全局相机参数（供其他模块使用）
        camera_param.cameraMatrix = camera_matrix_.clone();
        camera_param.distCoeff = dist_coeffs_.clone();
        camera_param.image_width = msg->width;
        camera_param.image_height = msg->height;

        // 传递相机参数给检测器
        if (detector_)
        {
            detector_->setCameraParams(camera_matrix_, dist_coeffs_);
            RCLCPP_INFO(this->get_logger(), "Camera info received and passed to detector");
        }
        else
        {
            RCLCPP_WARN(this->get_logger(), "Detector not initialized, camera params set globally only");
        }

        has_camera_info_ = true;
        RCLCPP_INFO(this->get_logger(), "Camera matrix: [%f, %f, %f; %f, %f, %f; %f, %f, %f]",
                    camera_matrix_.at<double>(0, 0), camera_matrix_.at<double>(0, 1), camera_matrix_.at<double>(0, 2),
                    camera_matrix_.at<double>(1, 0), camera_matrix_.at<double>(1, 1), camera_matrix_.at<double>(1, 2),
                    camera_matrix_.at<double>(2, 0), camera_matrix_.at<double>(2, 1), camera_matrix_.at<double>(2, 2));
    }


    /**
     * @brief Bayer图像回调 - 只做Bayer转换，调用公共处理函数
     */
    void bayerImageCallback(const ifr_interface::msg::BayerImage::SharedPtr msg)
    {
        RCLCPP_INFO_THROTTLE(this->get_logger(),*this->get_clock(), 5e3, "bayerImageCallback called");
        if (!use_bayer_image_) {
            RCLCPP_INFO_THROTTLE(this->get_logger(),*this->get_clock(), 5e3, "use_bayer_image_ is false, skipping");
            return;
        }

        // 检查aim_type，不为1（神符模式）时跳过处理
        if (current_aim_type_ != 1) {
            RCLCPP_INFO_THROTTLE(this->get_logger(),*this->get_clock(), 5e3, "aim_type is %d (not rune mode), skipping", current_aim_type_.load());
            return;
        }

        RCLCPP_INFO_THROTTLE(this->get_logger(),*this->get_clock(), 5e3, "Processing Bayer image...");

        try {
            // 1. Bayer图像 -> cv::Mat (CV_8UC1)
            cv::Mat bayer_img = cv::Mat(msg->height, msg->width, CV_8UC1, reinterpret_cast<void *>(msg->data));

            if (bayer_img.empty()) {
                RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 5000, "Empty Bayer frame received");
                return;
            }

            // 2. Bayer -> BGR 转换
            cv::Mat frame;
            cv::cvtColor(bayer_img, frame, cv::COLOR_BayerRG2RGB);

            if (frame.empty()) {
                RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 5000, "Failed to convert Bayer to BGR");
                // return;
            }
            // 3. 调用公共处理函数
            processImage(frame, msg->header);

        } catch (const std::exception& e) {
            RCLCPP_ERROR_THROTTLE(this->get_logger(), *this->get_clock(), 5000,
                "Exception in Bayer image callback: %s", e.what());
        }
    }

    /**
     * @brief 图像回调 - 只做编码转换，调用公共处理函数
     */
    void imageCallback(const sensor_msgs::msg::Image::SharedPtr msg)
    {
        RCLCPP_INFO_THROTTLE(this->get_logger(),*this->get_clock(), 5e3, "imageCallback called");
        if (use_bayer_image_) {
            RCLCPP_INFO_THROTTLE(this->get_logger(),*this->get_clock(), 5e3, "use_bayer_image_ is true, skipping regular image callback");
            return;
        }

        // 检查aim_type，不为1（神符模式）时跳过处理
        if (current_aim_type_ != 1) {
            RCLCPP_INFO_THROTTLE(this->get_logger(),*this->get_clock(), 5e3, "aim_type is %d (not rune mode), skipping", current_aim_type_.load());
            return;
        }

        RCLCPP_INFO_THROTTLE(this->get_logger(),*this->get_clock(), 5e3, "Processing raw image...");

        try {
            // 1. ROS图像 -> cv::Mat
            cv::Mat frame;
            if (msg->encoding == "bgr8") {
                frame = cv_bridge::toCvShare(msg, "bgr8")->image;
            } else if (msg->encoding == "rgb8") {
                cv::Mat rgb = cv_bridge::toCvShare(msg, "rgb8")->image;
                cv::cvtColor(rgb, frame, cv::COLOR_RGB2BGR);
            } else if (msg->encoding == "mono8") {
                cv::Mat gray = cv_bridge::toCvShare(msg, "mono8")->image;
                cv::cvtColor(gray, frame, cv::COLOR_GRAY2BGR);
            } else if (msg->encoding == "bayer_rggb8") {
                cv::Mat bayer = cv_bridge::toCvShare(msg, "mono8")->image;
                cv::cvtColor(bayer, frame, cv::COLOR_BayerRG2BGR);
            } else if (msg->encoding == "bayer_bggr8") {
                cv::Mat bayer = cv_bridge::toCvShare(msg, "mono8")->image;
                cv::cvtColor(bayer, frame, cv::COLOR_BayerBG2BGR);
            } else {
                RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 5000,
                    "Unsupported image encoding: %s", msg->encoding.c_str());
                return;
            }

            if (frame.empty()) {
                RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 5000, "Empty frame received");
                return;
            }

            // 2. 调用公共处理函数
            processImage(frame, msg->header);

        } catch (const cv_bridge::Exception& e) {
            RCLCPP_ERROR_THROTTLE(this->get_logger(), *this->get_clock(), 5000,
                "CV Bridge exception: %s", e.what());
        } catch (const std::exception& e) {
            RCLCPP_ERROR_THROTTLE(this->get_logger(), *this->get_clock(), 5000,
                "Exception in image callback: %s", e.what());
        }
    }

    /**
     * @brief 核心图像处理函数（复用）
     * @param frame BGR格式的OpenCV图像
     * @param header 原始图像消息头
     */
    void processImage(const cv::Mat& frame, const std_msgs::msg::Header& header)
    {
        // 1. 封装DetectorInput
        DetectorInput input;
        input.setImage(frame);
        input.setTick(this->get_clock()->now().nanoseconds());

        // 使用最新的陀螺仪数据
        input.setGyroData(latest_gyro_data_);

        input.setColor(target_color_);
        input.setColorThresh(color_thresh_);

        // 设置上一帧的特征节点（即使为空也要设置，避免属性未设置错误）
        input.setFeatureNodes(prev_groups_);

        // 2. 调用检测器
        DetectorOutput output;
        detector_->detect(input, output);

        // 保存结果用于下一帧
        prev_groups_ = output.getFeatureNodes();

        // 调试日志：输出检测状态
        if (debug_show_) {
            RCLCPP_INFO_THROTTLE(this->get_logger(),*this->get_clock(), 5e3,
                "Detection - valid: %s, groups: %zu",
                output.getValid() ? "true" : "false", prev_groups_.size());
        }

        // 3. 提取位姿并发布目标
        if (output.getValid() && !prev_groups_.empty()) {
            auto rune_group = RuneGroup::cast(prev_groups_.front());
            if (rune_group) {
                auto buff_msg = extractBuffData(rune_group, header);
                buff_data_pub_->publish(buff_msg);

                if (debug_show_) {
                    RCLCPP_INFO(this->get_logger(),
                        "Buff target detected - has_target: %s, valid_pnp: %s, "
                        "angle: %.3f, pos: [%.3f, %.3f, %.3f]",
                        buff_msg.has_target ? "true" : "false",
                        buff_msg.valid_pnp ? "true" : "false",
                        buff_msg.angle,
                        buff_msg.pose.position.x, buff_msg.pose.position.y, buff_msg.pose.position.z);

                    // 发布调试图像（内部会根据间隔控制频率，并延迟生成二值化图像）
                    publishDebugImages(frame, rune_group, header);

                    // 发布Foxglove调试图像标注
                    publishDebugAnnotations(rune_group, header);

                    // 发布原始检测结果调试图像标注
                    publishRawDetections(header);

                    // 发布诊断信息（不受debug_show_限制，始终发布）
                    publishRuneDiagnostics(rune_group, header);
                }
            } else if (debug_show_) {
                RCLCPP_WARN(this->get_logger(),
                    "Detection failed - RuneGroup cast failed, groups: %zu", prev_groups_.size());
                publishDebugImages(frame, nullptr, header);
                publishDebugAnnotations(nullptr, header);
            }
        } else {
            // 发布无目标状态
            rm_interface::msg::BuffData buff_msg;
            buff_msg.header = header;
            buff_msg.header.frame_id = "camera_link";
            buff_msg.has_target = false;
            buff_msg.valid_pnp = false;
            buff_msg.pose = geometry_msgs::msg::Pose();
            buff_msg.angle = 0.0f;
            buff_data_pub_->publish(buff_msg);

            // 发布无目标诊断信息
            rm_interface::msg::RuneDiagnostics diag_msg;
            diag_msg.header = header;
            diag_msg.header.frame_id = "camera_link";
            diag_msg.has_detection = false;
            diag_msg.has_target = false;
            diag_msg.valid_pnp = false;
            if (diagnostics_pub_) {
                diagnostics_pub_->publish(diag_msg);
            }

            // 即使未检测到目标，也发布调试图像
            if (debug_show_) {
                RCLCPP_INFO_THROTTLE(this->get_logger(),*this->get_clock(), 5e3,
                    "No target - valid: %s, groups: %zu",
                    output.getValid() ? "true" : "false", prev_groups_.size());
                publishDebugImages(frame, nullptr, header);
                publishDebugAnnotations(nullptr, header);
                publishRawDetections(header);
            }
        }
    }

    /**
     * @brief 发布调试图像
     * @note 只在满足时间间隔条件时才生成和发布二值化图像，减少CPU开销
     */
    void publishDebugImages(const cv::Mat& frame,
                            const std::shared_ptr<RuneGroup>& rune_group,
                            const std_msgs::msg::Header& header)
    {
        auto now = this->now();
        // 检查是否到了发送时间（时间间隔控制）
        if ((now - last_debug_image_time_).nanoseconds() / 1e6 < debug_image_interval_ms_) {
            return;
        }
        last_debug_image_time_ = now;

        // 只在有订阅者时才生成二值化图像（延迟生成，减少CPU开销）
        if (debug_binary_pub_.getNumSubscribers() > 0) {
            cv::Mat binary_img;
            RuneDetector::binary(frame, binary_img, target_color_, color_thresh_);
            
            if (!binary_img.empty()) {
                cv_bridge::CvImage cv_bridge;
                cv_bridge.image = binary_img;
                cv_bridge.encoding = "mono8";
                cv_bridge.header = header;
                debug_binary_pub_.publish(cv_bridge.toImageMsg());
            }
        }

        // 发布检测结果绘制图
        if (debug_detected_pub_.getNumSubscribers() > 0) {
            cv::Mat detected_img = frame.clone();
            
            if (rune_group) {
                // 绘制检测到的特征
                rune_group->drawFeature(detected_img);
            }
            
            cv_bridge::CvImage cv_bridge;
            cv_bridge.image = detected_img;
            cv_bridge.encoding = "bgr8";
            cv_bridge.header = header;
            debug_detected_pub_.publish(cv_bridge.toImageMsg());
        }
    }

    /**
     * @brief 从RuneGroup提取BuffData消息（精简为串口需要的5个字段）
     * @param rune_group 检测到的神符组
     * @param image_header 图像消息头
     * @return BuffData消息
     */
    rm_interface::msg::BuffData extractBuffData(const std::shared_ptr<RuneGroup>& rune_group,
                                                 const std_msgs::msg::Header& image_header)
    {
        rm_interface::msg::BuffData buff_msg;
        buff_msg.header = image_header;
        buff_msg.header.frame_id = "camera_link";
        buff_msg.has_target = true;

        // 获取位姿数据 (相机坐标系)
        PoseNode cam_pnp_data;
        bool has_pose = false;

        // 优先从滤波器获取位姿
        if (rune_group->getCamPnpDataFromFilter(cam_pnp_data)) {
            has_pose = true;
            buff_msg.valid_pnp = true;
        } else if (rune_group->getCamPnpDataFromPast(cam_pnp_data)) {
            has_pose = true;
            buff_msg.valid_pnp = false;  // 预测数据不算有效PnP
        } else {
            buff_msg.valid_pnp = false;
        }

        if (has_pose) {
            // 设置 Pose (position + orientation)
            auto tvec = cam_pnp_data.tvec();
            auto rvec = cam_pnp_data.rvec();

            // 位置 (相机坐标系下的3D位置)
            buff_msg.pose.position.x = tvec[0];
            buff_msg.pose.position.y = tvec[1];
            buff_msg.pose.position.z = tvec[2];

            // 方向 (旋转向量 -> 四元数)
            cv::Mat rvec_mat = (cv::Mat_<double>(3, 1) << rvec[0], rvec[1], rvec[2]);
            cv::Mat rot_mat;
            cv::Rodrigues(rvec_mat, rot_mat);

            tf2::Matrix3x3 tf_rot(
                rot_mat.at<double>(0,0), rot_mat.at<double>(0,1), rot_mat.at<double>(0,2),
                rot_mat.at<double>(1,0), rot_mat.at<double>(1,1), rot_mat.at<double>(1,2),
                rot_mat.at<double>(2,0), rot_mat.at<double>(2,1), rot_mat.at<double>(2,2)
            );
            tf2::Quaternion tf_quat;
            tf_rot.getRotation(tf_quat);
            buff_msg.pose.orientation.x = tf_quat.x();
            buff_msg.pose.orientation.y = tf_quat.y();
            buff_msg.pose.orientation.z = tf_quat.z();
            buff_msg.pose.orientation.w = tf_quat.w();

            // 获取当前旋转角度 (作为预测角度)
            float rotate_angle = 0.0f;
            if (rune_group->getCurrentRotateAngle(rotate_angle)) {
                buff_msg.angle = rotate_angle;
            }
        } else {
            buff_msg.has_target = false;
            buff_msg.valid_pnp = false;
            buff_msg.pose = geometry_msgs::msg::Pose();
            buff_msg.angle = 0.0f;
        }

        return buff_msg;
    }

    /**
     * @brief 从RuneGroup提取完整的RuneDiagnostics诊断信息
     * @param rune_group 检测到的神符组
     * @param image_header 图像消息头
     * @return RuneDiagnostics消息
     */
    rm_interface::msg::RuneDiagnostics extractRuneDiagnostics(
        const std::shared_ptr<RuneGroup>& rune_group,
        const std_msgs::msg::Header& image_header)
    {
        rm_interface::msg::RuneDiagnostics diag;
        diag.header = image_header;
        diag.header.frame_id = "camera_link";

        if (!rune_group) {
            diag.has_detection = false;
            diag.has_target = false;
            diag.valid_pnp = false;
            return diag;
        }

        diag.has_detection = true;
        diag.has_target = true;

        // --- 获取PnP位姿 ---
        PoseNode cam_pnp_data;
        if (rune_group->getCamPnpDataFromFilter(cam_pnp_data)) {
            diag.valid_pnp = true;
        } else if (rune_group->getCamPnpDataFromPast(cam_pnp_data)) {
            diag.valid_pnp = false;
        } else {
            diag.valid_pnp = false;
        }

        // --- 位姿填充 ---
        if (diag.valid_pnp || rune_group->getCamPnpDataFromPast(cam_pnp_data)) {
            auto tvec = cam_pnp_data.tvec();
            auto rvec = cam_pnp_data.rvec();
            diag.cam_pose.position.x = tvec[0];
            diag.cam_pose.position.y = tvec[1];
            diag.cam_pose.position.z = tvec[2];

            cv::Mat rvec_mat = (cv::Mat_<double>(3, 1) << rvec[0], rvec[1], rvec[2]);
            cv::Mat rot_mat;
            cv::Rodrigues(rvec_mat, rot_mat);
            tf2::Matrix3x3 tf_rot(
                rot_mat.at<double>(0,0), rot_mat.at<double>(0,1), rot_mat.at<double>(0,2),
                rot_mat.at<double>(1,0), rot_mat.at<double>(1,1), rot_mat.at<double>(1,2),
                rot_mat.at<double>(2,0), rot_mat.at<double>(2,1), rot_mat.at<double>(2,2)
            );
            tf2::Quaternion tf_quat;
            tf_rot.getRotation(tf_quat);
            diag.cam_pose.orientation.x = tf_quat.x();
            diag.cam_pose.orientation.y = tf_quat.y();
            diag.cam_pose.orientation.z = tf_quat.z();
            diag.cam_pose.orientation.w = tf_quat.w();
        }

        // --- 陀螺仪位姿 ---
        if (rune_group->isSetLastValidPoseGyro()) {
            auto gyro_pose = rune_group->getLastValidPoseGyro();
            auto tvec = gyro_pose.tvec();
            auto rvec = gyro_pose.rvec();
            diag.gyro_pose.position.x = tvec[0];
            diag.gyro_pose.position.y = tvec[1];
            diag.gyro_pose.position.z = tvec[2];
            cv::Mat rvec_mat = (cv::Mat_<double>(3, 1) << rvec[0], rvec[1], rvec[2]);
            cv::Mat rot_mat;
            cv::Rodrigues(rvec_mat, rot_mat);
            tf2::Matrix3x3 tf_rot(
                rot_mat.at<double>(0,0), rot_mat.at<double>(0,1), rot_mat.at<double>(0,2),
                rot_mat.at<double>(1,0), rot_mat.at<double>(1,1), rot_mat.at<double>(1,2),
                rot_mat.at<double>(2,0), rot_mat.at<double>(2,1), rot_mat.at<double>(2,2)
            );
            tf2::Quaternion tf_quat;
            tf_rot.getRotation(tf_quat);
            diag.gyro_pose.orientation.x = tf_quat.x();
            diag.gyro_pose.orientation.y = tf_quat.y();
            diag.gyro_pose.orientation.z = tf_quat.z();
            diag.gyro_pose.orientation.w = tf_quat.w();
        }

        // --- 中心估计 ---
        if (rune_group->isSetCenterEstimationInfo()) {
            auto info = rune_group->getCenterEstimationInfo();
            diag.center_estimation_valid = info.is_valid;
            diag.center_gyro.x = info.pos_to_gyro.x;
            diag.center_gyro.y = info.pos_to_gyro.y;
            diag.center_gyro.z = info.pos_to_gyro.z;
        } else {
            diag.center_estimation_valid = false;
        }

        // --- 角度信息 ---
        float rotate_angle = 0.0f;
        if (rune_group->getCurrentRotateAngle(rotate_angle)) {
            diag.current_angle = rotate_angle;
        }

        // --- 追踪器统计 ---
        auto trackers = rune_group->getTrackers();
        diag.tracker_count = static_cast<uint8_t>(trackers.size());

        int active_targets = 0;
        bool found_center = false;
        bool found_target = false;
        bool found_fan = false;
        bool found_active_target = false;
        cv::Point2f center_img(0, 0);
        cv::Point2f active_target_img(0, 0);

        for (const auto& tracker : trackers) {
            auto combo = TrackingFeatureNode::cast(tracker);
            if (!combo) continue;
            const auto& child_features = combo->getChildFeatures();

            // 中心R
            auto center_it = child_features.find(FeatureNode::ChildFeatureType::RUNE_CENTER);
            if (center_it != child_features.end()) {
                auto rune_center = RuneCenter::cast(center_it->second);
                if (rune_center) {
                    found_center = true;
                    center_img = rune_center->imageCache().getCenter();
                }
            }

            // 靶心
            auto target_it = child_features.find(FeatureNode::ChildFeatureType::RUNE_TARGET);
            if (target_it != child_features.end()) {
                auto rune_target = RuneTarget::cast(target_it->second);
                if (rune_target) {
                    found_target = true;
                    if (rune_target->getActiveFlag()) {
                        found_active_target = true;
                        active_target_img = rune_target->imageCache().getCenter();
                        active_targets++;
                    }
                }
            }

            // 扇叶
            auto fan_it = child_features.find(FeatureNode::ChildFeatureType::RUNE_FAN);
            if (fan_it != child_features.end()) {
                auto rune_fan = RuneFan::cast(fan_it->second);
                if (rune_fan) {
                    found_fan = true;
                }
            }
        }

        diag.has_rune_center = found_center;
        diag.has_rune_target = found_target;
        diag.has_rune_fan = found_fan;
        diag.has_active_target = found_active_target;
        diag.is_valid_group = found_center && found_target && found_fan;
        diag.active_target_count = static_cast<uint8_t>(active_targets);

        diag.center_image_x = center_img.x;
        diag.center_image_y = center_img.y;
        diag.active_target_image_x = active_target_img.x;
        diag.active_target_image_y = active_target_img.y;

        float dx = active_target_img.x - center_img.x;
        float dy = active_target_img.y - center_img.y;
        diag.image_radius = std::sqrt(dx * dx + dy * dy);

        // --- 原始检测计数（从detector获取） ---
        auto raw_detection = detector_->getLastRawDetection();
        diag.raw_centers = static_cast<uint8_t>(raw_detection.raw_centers.size());
        diag.raw_targets = static_cast<uint8_t>(raw_detection.raw_targets_inactive.size() + raw_detection.raw_targets_active.size());
        diag.raw_fans = static_cast<uint8_t>(raw_detection.raw_fans_inactive.size() + raw_detection.raw_fans_active.size());
        diag.filtered_centers = static_cast<uint8_t>(raw_detection.filtered_centers.size());
        diag.filtered_targets = static_cast<uint8_t>(raw_detection.filtered_targets_inactive.size() + raw_detection.filtered_targets_active.size());
        diag.filtered_fans = static_cast<uint8_t>(raw_detection.filtered_fans_inactive.size() + raw_detection.filtered_fans_active.size());
        diag.matched_combos = static_cast<uint8_t>(raw_detection.matched_features.size());

        // --- 滤波器与状态 ---
        diag.vanish_count = static_cast<uint8_t>(rune_group->getVanishNum());
        diag.extreme_pose_rejected = false;  // 需要后续从reject日志中获取
        diag.roll_correction_applied = false;
        diag.filter_converged = diag.valid_pnp;  // 简化：有有效PnP就认为收敛
        diag.target_switched = false;  // 需要后续追踪逻辑

        // --- 人可读诊断文本 ---
        if (!diag.has_rune_center) diag.rejection_reasons.push_back("missing_center");
        if (!diag.has_rune_target) diag.rejection_reasons.push_back("missing_target");
        if (!diag.has_rune_fan) diag.rejection_reasons.push_back("missing_fan");
        if (!diag.valid_pnp) diag.rejection_reasons.push_back("pnp_failed");
        if (diag.vanish_count > 0) diag.rejection_reasons.push_back("vanish_count=" + std::to_string(diag.vanish_count));

        return diag;
    }

    /**
     * @brief 发布诊断信息和3D Marker
     */
    void publishRuneDiagnostics(const std::shared_ptr<RuneGroup>& rune_group,
                                const std_msgs::msg::Header& header)
    {
        // 节流控制：最多diagnostics_interval_ms_发一次
        auto now = this->now();
        if ((now - last_diagnostics_time_).nanoseconds() / 1e6 < diagnostics_interval_ms_) {
            return;
        }
        last_diagnostics_time_ = now;

        auto diag = extractRuneDiagnostics(rune_group, header);
        if (diagnostics_pub_) {
            diagnostics_pub_->publish(diag);
        }

        // 发布3D Marker（仅在debug模式下且有订阅者时）
        if (debug_marker_pub_ && debug_marker_pub_->get_subscription_count() > 0) {
            publishDebugMarkers(rune_group, header);
        }
    }

    /**
     * @brief 发布3D调试Marker（中心点、预测点）
     */
    void publishDebugMarkers(const std::shared_ptr<RuneGroup>& rune_group,
                             const std_msgs::msg::Header& header)
    {
        visualization_msgs::msg::MarkerArray marker_array;

        if (!rune_group) {
            // 发送DELETEALL清空旧marker
            visualization_msgs::msg::Marker del;
            del.header = header;
            del.ns = "rune_debug";
            del.action = visualization_msgs::msg::Marker::DELETEALL;
            marker_array.markers.push_back(del);
            debug_marker_pub_->publish(marker_array);
            return;
        }

        // Marker 1: 中心估计点（红色球体）
        if (rune_group->isSetCenterEstimationInfo()) {
            auto info = rune_group->getCenterEstimationInfo();
            if (info.is_valid) {
                visualization_msgs::msg::Marker center_marker;
                center_marker.header = header;
                center_marker.header.frame_id = "odom";
                center_marker.ns = "rune_debug";
                center_marker.id = 1;
                center_marker.type = visualization_msgs::msg::Marker::SPHERE;
                center_marker.action = visualization_msgs::msg::Marker::ADD;
                center_marker.pose.position.x = info.pos_to_gyro.x;
                center_marker.pose.position.y = info.pos_to_gyro.y;
                center_marker.pose.position.z = info.pos_to_gyro.z;
                center_marker.scale.x = 0.1;
                center_marker.scale.y = 0.1;
                center_marker.scale.z = 0.1;
                center_marker.color.r = 1.0;
                center_marker.color.g = 0.0;
                center_marker.color.b = 0.0;
                center_marker.color.a = 0.8;
                center_marker.lifetime = rclcpp::Duration::from_seconds(0.2);
                marker_array.markers.push_back(center_marker);
            }
        }

        // Marker 2: 当前位姿坐标轴（ARROW）
        PoseNode cam_pnp;
        if (rune_group->getCamPnpDataFromFilter(cam_pnp) || rune_group->getCamPnpDataFromPast(cam_pnp)) {
            visualization_msgs::msg::Marker pose_marker;
            pose_marker.header = header;
            pose_marker.header.frame_id = "camera_link";
            pose_marker.ns = "rune_debug";
            pose_marker.id = 2;
            pose_marker.type = visualization_msgs::msg::Marker::ARROW;
            pose_marker.action = visualization_msgs::msg::Marker::ADD;

            auto tvec = cam_pnp.tvec();
            auto rvec = cam_pnp.rvec();
            pose_marker.pose.position.x = tvec[0];
            pose_marker.pose.position.y = tvec[1];
            pose_marker.pose.position.z = tvec[2];

            cv::Mat rvec_mat = (cv::Mat_<double>(3, 1) << rvec[0], rvec[1], rvec[2]);
            cv::Mat rot_mat;
            cv::Rodrigues(rvec_mat, rot_mat);
            tf2::Matrix3x3 tf_rot(
                rot_mat.at<double>(0,0), rot_mat.at<double>(0,1), rot_mat.at<double>(0,2),
                rot_mat.at<double>(1,0), rot_mat.at<double>(1,1), rot_mat.at<double>(1,2),
                rot_mat.at<double>(2,0), rot_mat.at<double>(2,1), rot_mat.at<double>(2,2)
            );
            tf2::Quaternion tf_quat;
            tf_rot.getRotation(tf_quat);
            pose_marker.pose.orientation.x = tf_quat.x();
            pose_marker.pose.orientation.y = tf_quat.y();
            pose_marker.pose.orientation.z = tf_quat.z();
            pose_marker.pose.orientation.w = tf_quat.w();

            pose_marker.scale.x = 0.3;  // shaft length
            pose_marker.scale.y = 0.05; // shaft width
            pose_marker.scale.z = 0.05; // head width
            pose_marker.color.r = 0.0;
            pose_marker.color.g = 1.0;
            pose_marker.color.b = 0.0;
            pose_marker.color.a = 0.8;
            pose_marker.lifetime = rclcpp::Duration::from_seconds(0.2);
            marker_array.markers.push_back(pose_marker);
        }

        debug_marker_pub_->publish(marker_array);
    }

    /**
     * @brief 将旋转矩阵转换为欧拉角 (ZYX顺序)
     */
    cv::Vec3d rotationMatrixToEulerAngles(const cv::Mat& R) const
    {
        // 确保是3x3矩阵
        CV_Assert(R.rows == 3 && R.cols == 3);

        double sy = std::sqrt(R.at<double>(0,0) * R.at<double>(0,0) + R.at<double>(1,0) * R.at<double>(1,0));
        bool singular = sy < 1e-6;

        double x, y, z;
        if (!singular) {
            x = std::atan2(R.at<double>(2,1), R.at<double>(2,2));
            y = std::atan2(-R.at<double>(2,0), sy);
            z = std::atan2(R.at<double>(1,0), R.at<double>(0,0));
        } else {
            x = std::atan2(-R.at<double>(1,2), R.at<double>(1,1));
            y = std::atan2(-R.at<double>(2,0), sy);
            z = 0;
        }
        return cv::Vec3d(x, y, z);
    }
    

    /**
     * @brief 创建Foxglove颜色消息
     */
    foxglove_msgs::msg::Color createColor(float r, float g, float b, float a = 1.0)
    {
        foxglove_msgs::msg::Color color;
        color.r = r;
        color.g = g;
        color.b = b;
        color.a = a;
        return color;
    }

    /**
     * @brief 创建Foxglove 2D点消息
     */
    foxglove_msgs::msg::Point2 createPoint2(float x, float y)
    {
        foxglove_msgs::msg::Point2 point;
        point.x = x;
        point.y = y;
        return point;
    }

    /**
     * @brief 发布Foxglove调试图像标注
     * 
     * 使用ImageAnnotations消息发布检测到的神符特征可视化信息：
     * - 中心R (RuneCenter): 黄色圆形标注
     * - 激活标靶 (RuneTarget): 红色LINE_LOOP轮廓
     * - 未激活标靶 (RuneTarget): 蓝色LINE_LOOP轮廓
     * - 激活扇叶 (RuneFan): 绿色LINE_LOOP轮廓
     * - 未激活扇叶 (RuneFan): 青色LINE_LOOP轮廓
     * - 文本信息: 显示检测统计
     */
    void publishDebugAnnotations(const std::shared_ptr<RuneGroup>& rune_group,
                                  const std_msgs::msg::Header& header)
    {
        if (!debug_annotations_pub_) {
            return;
        }

        // 标注不降采样
        // // 检查时间间隔 - 使用独立的时间戳
        // auto now = this->now();
        // if ((now - last_annotations_time_).nanoseconds() / 1e6 < debug_image_interval_ms_) {
        //     return;
        // }
        // last_annotations_time_ = now;

        foxglove_msgs::msg::ImageAnnotations annotations;
        annotations.circles.clear();
        annotations.points.clear();
        annotations.texts.clear();

        // 定义颜色
        auto color_yellow = createColor(1.0, 1.0, 0.0, 1.0);   // 中心R
        auto color_red = createColor(1.0, 0.0, 0.0, 1.0);      // 激活标靶
        auto color_blue = createColor(0.0, 0.0, 1.0, 1.0);     // 未激活标靶
        auto color_green = createColor(0.0, 1.0, 0.0, 1.0);    // 激活扇叶
        auto color_cyan = createColor(0.0, 1.0, 1.0, 1.0);     // 未激活扇叶
        auto color_white = createColor(1.0, 1.0, 1.0, 1.0);    // 文本
        auto color_black = createColor(0.0, 0.0, 0.0, 0.7);    // 文本背景

        int target_count = 0;
        int fan_count = 0;
        int active_target_count = 0;
        int active_fan_count = 0;

        if (rune_group) {
            // 遍历所有追踪器（特征组合）
            auto trackers = rune_group->getTrackers();
            for (const auto& tracker : trackers) {
                auto combo = TrackingFeatureNode::cast(tracker);
                if (!combo) continue;

                const auto& child_features = combo->getChildFeatures();

                // 处理中心R (RuneCenter)
                auto center_it = child_features.find(FeatureNode::ChildFeatureType::RUNE_CENTER);
                if (center_it != child_features.end()) {
                    auto rune_center = RuneCenter::cast(center_it->second);
                    if (rune_center) {
                        const auto& image_cache = rune_center->imageCache();
                        cv::Point2f center_point = image_cache.getCenter();

                        // 添加黄色圆形标注
                        foxglove_msgs::msg::CircleAnnotation circle;
                        circle.timestamp = header.stamp;
                        circle.position = createPoint2(center_point.x, center_point.y);
                        circle.diameter = 20.0;   // 20像素直径
                        circle.thickness = 2.0;
                        circle.fill_color = createColor(0.0, 0.0, 0.0, 0.0);  // 透明填充
                        circle.outline_color = color_yellow;
                        annotations.circles.push_back(circle);
                    }
                }

                // 处理标靶 (RuneTarget)
                auto target_it = child_features.find(FeatureNode::ChildFeatureType::RUNE_TARGET);
                if (target_it != child_features.end()) {
                    auto rune_target = RuneTarget::cast(target_it->second);
                    if (rune_target) {
                        target_count++;
                        bool is_active = rune_target->getActiveFlag();
                        if (is_active) active_target_count++;

                        const auto& image_cache = rune_target->imageCache();
                        auto corners = image_cache.getCorners();

                        if (!corners.empty()) {
                            foxglove_msgs::msg::PointsAnnotation points_ann;
                            points_ann.timestamp = header.stamp;
                            points_ann.type = foxglove_msgs::msg::PointsAnnotation::LINE_LOOP;
                            points_ann.outline_color = is_active ? color_red : color_blue;
                            points_ann.fill_color = createColor(0.0, 0.0, 0.0, 0.0);
                            points_ann.thickness = 2.0;

                            for (const auto& corner : corners) {
                                points_ann.points.push_back(createPoint2(corner.x, corner.y));
                            }
                            annotations.points.push_back(points_ann);
                        }
                    }
                }

                // 处理扇叶 (RuneFan)
                auto fan_it = child_features.find(FeatureNode::ChildFeatureType::RUNE_FAN);
                if (fan_it != child_features.end()) {
                    auto rune_fan = RuneFan::cast(fan_it->second);
                    if (rune_fan) {
                        fan_count++;
                        bool is_active = rune_fan->getActiveFlag();
                        if (is_active) active_fan_count++;

                        const auto& image_cache = rune_fan->imageCache();
                        auto corners = image_cache.getCorners();

                        if (!corners.empty()) {
                            foxglove_msgs::msg::PointsAnnotation points_ann;
                            points_ann.timestamp = header.stamp;
                            points_ann.type = foxglove_msgs::msg::PointsAnnotation::LINE_LOOP;
                            points_ann.outline_color = is_active ? color_green : color_cyan;
                            points_ann.fill_color = createColor(0.0, 0.0, 0.0, 0.3);  // 半透明填充
                            points_ann.thickness = 2.0;

                            for (const auto& corner : corners) {
                                points_ann.points.push_back(createPoint2(corner.x, corner.y));
                            }
                            annotations.points.push_back(points_ann);
                        }
                    }
                }
            }
        }

        // 添加文本信息
        foxglove_msgs::msg::TextAnnotation text_ann;
        text_ann.timestamp = header.stamp;
        text_ann.position = createPoint2(10.0, 30.0);
        text_ann.text = "Targets: " + std::to_string(target_count) + 
                       " (Active: " + std::to_string(active_target_count) + ") | " +
                       "Fans: " + std::to_string(fan_count) + 
                       " (Active: " + std::to_string(active_fan_count) + ")";
        text_ann.font_size = 16.0;
        text_ann.text_color = color_white;
        text_ann.background_color = color_black;
        annotations.texts.push_back(text_ann);

        // 添加状态文本（第二行）
        foxglove_msgs::msg::TextAnnotation status_ann;
        status_ann.timestamp = header.stamp;
        status_ann.position = createPoint2(10.0, 55.0);
        if (rune_group) {
            status_ann.text = "RuneGroup: Valid | Trackers: " + std::to_string(rune_group->getTrackers().size());
        } else {
            status_ann.text = "RuneGroup: None";
        }
        status_ann.font_size = 14.0;
        status_ann.text_color = color_yellow;
        status_ann.background_color = color_black;
        annotations.texts.push_back(status_ann);

        // 发布标注
        debug_annotations_pub_->publish(annotations);
    }

    /**
     * @brief 发布原始检测结果调试图像标注
     * 
     * 使用ImageAnnotations消息发布所有原始检测结果的可视化信息：
     * - 原始中心R (RuneCenter): 半透明黄色圆形
     * - 原始靶心 (RuneTarget): 粉色半透明轮廓
     * - 原始扇叶 (RuneFan): 橙色半透明轮廓
     * - 筛选后中心R: 实心黄色圆形（更大）
     * - 筛选后激活靶心: 红色
     * - 筛选后未激活靶心: 蓝色
     * - 筛选后激活扇叶: 绿色
     * - 筛选后未激活扇叶: 青色
     * - 文本信息: 显示各类特征数量统计
     */
    void publishRawDetections(const std_msgs::msg::Header& header)
    {
        if (!debug_raw_detections_pub_) {
            return;
        }

        foxglove_msgs::msg::ImageAnnotations annotations;
        annotations.circles.clear();
        annotations.points.clear();
        annotations.texts.clear();

        // 定义颜色
        auto color_raw_center = createColor(1.0, 1.0, 0.0, 0.4);      // 原始中心R - 半透明黄色
        auto color_raw_target = createColor(1.0, 0.4, 0.7, 0.4);      // 原始靶心 - 粉色半透明
        auto color_raw_fan = createColor(1.0, 0.6, 0.0, 0.4);         // 原始扇叶 - 橙色半透明
        auto color_filtered_center = createColor(1.0, 1.0, 0.0, 1.0); // 筛选后中心R - 实心黄色
        auto color_filtered_active_target = createColor(1.0, 0.0, 0.0, 1.0);   // 筛选后激活靶心 - 红色
        auto color_filtered_inactive_target = createColor(0.0, 0.0, 1.0, 1.0); // 筛选后未激活靶心 - 蓝色
        auto color_filtered_active_fan = createColor(0.0, 1.0, 0.0, 1.0);      // 筛选后激活扇叶 - 绿色
        auto color_filtered_inactive_fan = createColor(0.0, 1.0, 1.0, 1.0);    // 筛选后未激活扇叶 - 青色
        auto color_white = createColor(1.0, 1.0, 1.0, 1.0);           // 文本
        auto color_black = createColor(0.0, 0.0, 0.0, 0.7);           // 文本背景

        // 获取原始检测结果
        const auto& raw_detection = detector_->getLastRawDetection();

        // 绘制原始中心R（半透明黄色圆形，小）
        for (const auto& center : raw_detection.raw_centers) {
            if (!center) continue;
            cv::Point2f center_point = center->imageCache().getCenter();

            foxglove_msgs::msg::CircleAnnotation circle;
            circle.timestamp = header.stamp;
            circle.position = createPoint2(center_point.x, center_point.y);
            circle.diameter = 15.0;   // 较小
            circle.thickness = 1.0;   // 细线
            circle.fill_color = color_raw_center;
            circle.outline_color = createColor(1.0, 1.0, 0.0, 0.6);
            annotations.circles.push_back(circle);
        }

        // 绘制原始未激活靶心（粉色半透明轮廓）
        for (const auto& target : raw_detection.raw_targets_inactive) {
            if (!target) continue;
            auto corners = target->imageCache().getCorners();
            if (corners.empty()) continue;

            foxglove_msgs::msg::PointsAnnotation points_ann;
            points_ann.timestamp = header.stamp;
            points_ann.type = foxglove_msgs::msg::PointsAnnotation::LINE_LOOP;
            points_ann.outline_color = createColor(1.0, 0.4, 0.7, 0.6);
            points_ann.fill_color = color_raw_target;
            points_ann.thickness = 1.0;  // 细线

            for (const auto& corner : corners) {
                points_ann.points.push_back(createPoint2(corner.x, corner.y));
            }
            annotations.points.push_back(points_ann);
        }

        // 绘制原始激活靶心（粉色半透明轮廓）
        for (const auto& target : raw_detection.raw_targets_active) {
            if (!target) continue;
            auto corners = target->imageCache().getCorners();
            if (corners.empty()) continue;

            foxglove_msgs::msg::PointsAnnotation points_ann;
            points_ann.timestamp = header.stamp;
            points_ann.type = foxglove_msgs::msg::PointsAnnotation::LINE_LOOP;
            points_ann.outline_color = createColor(1.0, 0.4, 0.7, 0.6);
            points_ann.fill_color = color_raw_target;
            points_ann.thickness = 1.0;  // 细线

            for (const auto& corner : corners) {
                points_ann.points.push_back(createPoint2(corner.x, corner.y));
            }
            annotations.points.push_back(points_ann);
        }

        // 绘制原始未激活扇叶（橙色半透明轮廓）
        for (const auto& fan : raw_detection.raw_fans_inactive) {
            if (!fan) continue;
            auto corners = fan->imageCache().getCorners();
            if (corners.empty()) continue;

            foxglove_msgs::msg::PointsAnnotation points_ann;
            points_ann.timestamp = header.stamp;
            points_ann.type = foxglove_msgs::msg::PointsAnnotation::LINE_LOOP;
            points_ann.outline_color = createColor(1.0, 0.6, 0.0, 0.6);
            points_ann.fill_color = color_raw_fan;
            points_ann.thickness = 1.0;  // 细线

            for (const auto& corner : corners) {
                points_ann.points.push_back(createPoint2(corner.x, corner.y));
            }
            annotations.points.push_back(points_ann);
        }

        // 绘制原始激活扇叶（橙色半透明轮廓）
        for (const auto& fan : raw_detection.raw_fans_active) {
            if (!fan) continue;
            auto corners = fan->imageCache().getCorners();
            if (corners.empty()) continue;

            foxglove_msgs::msg::PointsAnnotation points_ann;
            points_ann.timestamp = header.stamp;
            points_ann.type = foxglove_msgs::msg::PointsAnnotation::LINE_LOOP;
            points_ann.outline_color = createColor(1.0, 0.6, 0.0, 0.6);
            points_ann.fill_color = color_raw_fan;
            points_ann.thickness = 1.0;  // 细线

            for (const auto& corner : corners) {
                points_ann.points.push_back(createPoint2(corner.x, corner.y));
            }
            annotations.points.push_back(points_ann);
        }

        // 绘制筛选后的中心R（实心黄色圆形，更大）
        for (const auto& center : raw_detection.filtered_centers) {
            if (!center) continue;
            cv::Point2f center_point = center->imageCache().getCenter();

            foxglove_msgs::msg::CircleAnnotation circle;
            circle.timestamp = header.stamp;
            circle.position = createPoint2(center_point.x, center_point.y);
            circle.diameter = 25.0;   // 更大
            circle.thickness = 3.0;   // 粗线
            circle.fill_color = createColor(0.0, 0.0, 0.0, 0.0);  // 透明填充
            circle.outline_color = color_filtered_center;
            annotations.circles.push_back(circle);
        }

        // 绘制筛选后的未激活靶心（蓝色，粗线）
        for (const auto& target : raw_detection.filtered_targets_inactive) {
            if (!target) continue;
            auto corners = target->imageCache().getCorners();
            if (corners.empty()) continue;

            foxglove_msgs::msg::PointsAnnotation points_ann;
            points_ann.timestamp = header.stamp;
            points_ann.type = foxglove_msgs::msg::PointsAnnotation::LINE_LOOP;
            points_ann.outline_color = color_filtered_inactive_target;
            points_ann.fill_color = createColor(0.0, 0.0, 0.0, 0.0);
            points_ann.thickness = 3.0;  // 粗线

            for (const auto& corner : corners) {
                points_ann.points.push_back(createPoint2(corner.x, corner.y));
            }
            annotations.points.push_back(points_ann);
        }

        // 绘制筛选后的激活靶心（红色，粗线）
        for (const auto& target : raw_detection.filtered_targets_active) {
            if (!target) continue;
            auto corners = target->imageCache().getCorners();
            if (corners.empty()) continue;

            foxglove_msgs::msg::PointsAnnotation points_ann;
            points_ann.timestamp = header.stamp;
            points_ann.type = foxglove_msgs::msg::PointsAnnotation::LINE_LOOP;
            points_ann.outline_color = color_filtered_active_target;
            points_ann.fill_color = createColor(0.0, 0.0, 0.0, 0.0);
            points_ann.thickness = 3.0;  // 粗线

            for (const auto& corner : corners) {
                points_ann.points.push_back(createPoint2(corner.x, corner.y));
            }
            annotations.points.push_back(points_ann);
        }

        // 绘制筛选后的未激活扇叶（青色，粗线）
        for (const auto& fan : raw_detection.filtered_fans_inactive) {
            if (!fan) continue;
            auto corners = fan->imageCache().getCorners();
            if (corners.empty()) continue;

            foxglove_msgs::msg::PointsAnnotation points_ann;
            points_ann.timestamp = header.stamp;
            points_ann.type = foxglove_msgs::msg::PointsAnnotation::LINE_LOOP;
            points_ann.outline_color = color_filtered_inactive_fan;
            points_ann.fill_color = createColor(0.0, 0.0, 0.0, 0.0);
            points_ann.thickness = 3.0;  // 粗线

            for (const auto& corner : corners) {
                points_ann.points.push_back(createPoint2(corner.x, corner.y));
            }
            annotations.points.push_back(points_ann);
        }

        // 绘制筛选后的激活扇叶（绿色，粗线）
        for (const auto& fan : raw_detection.filtered_fans_active) {
            if (!fan) continue;
            auto corners = fan->imageCache().getCorners();
            if (corners.empty()) continue;

            foxglove_msgs::msg::PointsAnnotation points_ann;
            points_ann.timestamp = header.stamp;
            points_ann.type = foxglove_msgs::msg::PointsAnnotation::LINE_LOOP;
            points_ann.outline_color = color_filtered_active_fan;
            points_ann.fill_color = createColor(0.0, 0.0, 0.0, 0.0);
            points_ann.thickness = 3.0;  // 粗线

            for (const auto& corner : corners) {
                points_ann.points.push_back(createPoint2(corner.x, corner.y));
            }
            annotations.points.push_back(points_ann);
        }

        // 添加统计文本信息（放在图像右侧，避免与最终结果的标注重叠）
        const float right_x = 400.0;  // 右侧起始位置

        foxglove_msgs::msg::TextAnnotation text_ann;
        text_ann.timestamp = header.stamp;
        text_ann.position = createPoint2(right_x, 30.0);
        text_ann.text = "Raw - Centers: " + std::to_string(raw_detection.raw_centers.size()) +
                       " | Targets(I): " + std::to_string(raw_detection.raw_targets_inactive.size()) +
                       " (A): " + std::to_string(raw_detection.raw_targets_active.size()) +
                       " | Fans(I): " + std::to_string(raw_detection.raw_fans_inactive.size()) +
                       " (A): " + std::to_string(raw_detection.raw_fans_active.size());
        text_ann.font_size = 14.0;
        text_ann.text_color = color_white;
        text_ann.background_color = color_black;
        annotations.texts.push_back(text_ann);

        // 第二行：筛选后的统计
        foxglove_msgs::msg::TextAnnotation filtered_text_ann;
        filtered_text_ann.timestamp = header.stamp;
        filtered_text_ann.position = createPoint2(right_x, 55.0);
        filtered_text_ann.text = "Filtered - Centers: " + std::to_string(raw_detection.filtered_centers.size()) +
                                " | Targets(I): " + std::to_string(raw_detection.filtered_targets_inactive.size()) +
                                " (A): " + std::to_string(raw_detection.filtered_targets_active.size()) +
                                " | Fans(I): " + std::to_string(raw_detection.filtered_fans_inactive.size()) +
                                " (A): " + std::to_string(raw_detection.filtered_fans_active.size());
        filtered_text_ann.font_size = 14.0;
        filtered_text_ann.text_color = createColor(0.0, 1.0, 1.0, 1.0);  // 青色
        filtered_text_ann.background_color = color_black;
        annotations.texts.push_back(filtered_text_ann);

        // 第三行：匹配结果状态
        foxglove_msgs::msg::TextAnnotation match_text_ann;
        match_text_ann.timestamp = header.stamp;
        match_text_ann.position = createPoint2(right_x, 80.0);
        match_text_ann.text = "Matched: " + std::to_string(raw_detection.matched_features.size()) +
                             " | Valid: " + std::string(raw_detection.valid ? "Yes" : "No");
        match_text_ann.font_size = 14.0;
        match_text_ann.text_color = raw_detection.valid ? createColor(0.0, 1.0, 0.0, 1.0) : createColor(1.0, 0.0, 0.0, 1.0);
        match_text_ann.background_color = color_black;
        annotations.texts.push_back(match_text_ann);

        // 发布标注
        debug_raw_detections_pub_->publish(annotations);
    }

    // ROS2 订阅者和发布者
    rclcpp::Subscription<ifr_interface::msg::BayerImage>::SharedPtr image_sub_;
    rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr image_raw_sub_;
    rclcpp::Subscription<sensor_msgs::msg::CameraInfo>::SharedPtr camera_info_sub_;
    rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr gyro_sub_;
    rclcpp::Subscription<ifr_interface::msg::Team>::SharedPtr self_team_sub_;
    rclcpp::Subscription<rm_interface::msg::AimType>::SharedPtr aim_type_sub_;
    rclcpp::Publisher<rm_interface::msg::BuffData>::SharedPtr buff_data_pub_;

    // 调试图像发布者
    image_transport::Publisher debug_binary_pub_;
    image_transport::Publisher debug_detected_pub_;

    // Foxglove调试图像标注发布者
    rclcpp::Publisher<foxglove_msgs::msg::ImageAnnotations>::SharedPtr debug_annotations_pub_;

    // 原始检测结果调试图像标注发布者
    rclcpp::Publisher<foxglove_msgs::msg::ImageAnnotations>::SharedPtr debug_raw_detections_pub_;

    // 诊断信息发布者
    rclcpp::Publisher<rm_interface::msg::RuneDiagnostics>::SharedPtr diagnostics_pub_;

    // 3D Marker发布者
    rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr debug_marker_pub_;

    // 神符检测器
    std::unique_ptr<RuneDetector> detector_;
    
    // 上一帧的特征节点 (用于追踪)
    std::vector<FeatureNode_ptr> prev_groups_;

    // 相机参数
    cv::Mat camera_matrix_;
    cv::Mat dist_coeffs_;
    bool has_camera_info_;

    // 陀螺仪数据
    ::GyroData latest_gyro_data_;
    bool has_gyro_data_;

    // 参数
    PixChannel target_color_;
    int color_thresh_;
    bool debug_show_;
    bool use_bayer_image_;
    ifr_interface::defs::Team self_team_;

    // 调试图像发送间隔控制
    int debug_image_interval_ms_;
    int diagnostics_interval_ms_;
    rclcpp::Time last_debug_image_time_;
    rclcpp::Time last_annotations_time_;
    rclcpp::Time last_diagnostics_time_;

    // aim_type状态 (0=装甲板模式, 1=神符模式)
    std::atomic<uint8_t> current_aim_type_{0};
};
}

// 注册为组件化节点
RCLCPP_COMPONENTS_REGISTER_NODE(rm_buff::RuneBuffNode)
