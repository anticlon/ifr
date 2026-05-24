/// 版权所有: 北方工业大学 IFR 实验室 DreamTeam 战队感知组
/// Copyright: North China University of Technology IFR Laboratory DreamTeam Perception Group
/// 网站(Website): https://github.com/ifr-cv
/// 创建者(Creator): yuanlu <2573580691@qq.com>
#ifndef IFR_ROS2_RC24__PACKAGE_RC24_DOG_ARUCO__NODES__HPP
#define IFR_ROS2_RC24__PACKAGE_RC24_DOG_ARUCO__NODES__HPP

#include "rc24_dog_aruco/packet.hpp"
#include <foxglove_msgs/msg/image_marker_array.hpp>
#include <ifr_interface/msg/bayer_image.hpp>
#include <ifr_interface/msg/common_ptr.hpp>
#include <opencv2/objdetect/aruco_detector.hpp>
#include <rc_serial_lib/serial.hpp>
#include <rclcpp/node.hpp>
#include <rclcpp/node_options.hpp>
#include <rclcpp/subscription.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <tf2/LinearMath/Transform.h>
#include <visualization_msgs/msg/marker_array.hpp>
namespace rc24_dog_aruco {
    class NodeExport : public rclcpp::Node {
    public:
        NodeExport(const rclcpp::NodeOptions &opt = rclcpp::NodeOptions());
    };
    class NodeCamera : public rclcpp::Node {
        rclcpp::Subscription<ifr_interface::msg::BayerImage>::SharedPtr sub_img;
        rclcpp::Publisher<ifr_interface::msg::CommonPtr>::SharedPtr pub_img_back;
        rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr marker_pub;
        rclcpp::Subscription<sensor_msgs::msg::CameraInfo>::SharedPtr sub_cam_info;///< 相机参数

        void image_input(const ifr_interface::msg::BayerImage::SharedPtr msg);

        cv::aruco::Dictionary dictionary_;
        cv::aruco::DetectorParameters detectorParams_;
        cv::aruco::ArucoDetector detector_;

        std::vector<cv::Point3f> markerObjPoints_;
        cv::Matx33d cameraMatrix;         ///< 相机内参矩阵
        cv::Matx<double, 1, 5> distCoeffs;///< 相机畸变矩阵


        rc_serial_lib::SerialPort serial;
        packet::Pkg send_pkg;
        // std::vector<uint8_t> send_buffer;
        visualization_msgs::msg::Marker marker;
        visualization_msgs::msg::MarkerArray markers;

        /// @brief 计算yaw/distance和可视化标签
        void calcYawAndVisual(const cv::Matx33d &rmat, const cv::Vec3d &tvec, visualization_msgs::msg::Marker &marker, double &yaw, double &dis);
        void initMarker(double markerLength);

    public:
        NodeCamera(const rclcpp::NodeOptions &opt = rclcpp::NodeOptions());
    };
}// namespace rc24_dog_aruco
#endif// IFR_ROS2_RC24__PACKAGE_RC24_DOG_ARUCO__NODES__HPP
