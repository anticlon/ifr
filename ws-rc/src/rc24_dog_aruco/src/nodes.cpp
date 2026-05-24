/// 版权所有: 北方工业大学 IFR 实验室 DreamTeam 战队感知组
/// Copyright: North China University of Technology IFR Laboratory DreamTeam Perception Group
/// 网站(Website): https://github.com/ifr-cv
/// 创建者(Creator): yuanlu <2573580691@qq.com>
#include "rc24_dog_aruco/nodes.hpp"
#include "rc24_dog_aruco/packet.hpp"
#include <ament_index_cpp/get_package_share_directory.hpp>
#include <cmath>
#include <cstddef>
#include <filesystem>
#include <opencv2/calib3d.hpp>
#include <opencv2/core/base.hpp>
#include <opencv2/core/cvstd.hpp>
#include <opencv2/core/matx.hpp>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>
#include <opencv2/objdetect/aruco_detector.hpp>
#include <queue>
#include <rclcpp/logging.hpp>
#include <rclcpp/utilities.hpp>
#include <sensor_msgs/msg/detail/camera_info__struct.hpp>
#include <std_msgs/msg/detail/float32_multi_array__struct.hpp>
#include <std_msgs/msg/float32_multi_array.hpp>
#include <string>
#include <tf2/LinearMath/Matrix3x3.h>
#include <tf2/LinearMath/Transform.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.h>
namespace rc24_dog_aruco {


    NodeExport::NodeExport(const rclcpp::NodeOptions &opt)
        : rclcpp::Node("dog_aruco_export", opt) {

        std::filesystem::path fp_this = __FILE__;
        auto root_dir = fp_this.parent_path().parent_path();

        RCLCPP_INFO_STREAM(this->get_logger(), "Start export");
        std::filesystem::path fp_markers = declare_parameter("markers", "");
        std::filesystem::path fp_params = declare_parameter("params", "");


        if (!fp_markers.empty()) {
            fp_markers = root_dir / fp_markers;
            RCLCPP_INFO_STREAM(this->get_logger(), "markers: " << fp_markers);
            auto dictionary = cv::aruco::getPredefinedDictionary(cv::aruco::DICT_4X4_50);
            std::filesystem::create_directory(fp_markers);
            const auto num = dictionary.bytesList.rows;
            for (int i = 0; i < num; i++) {
                cv::Mat markerImage;
                cv::aruco::generateImageMarker(dictionary, i, 500, markerImage, 1);
                const auto fp = fp_markers / ("marker" + std::to_string(i) + ".png");
                cv::imwrite(fp.string(), markerImage);
            }
        }
        if (!fp_params.empty()) {
            fp_params = root_dir / fp_params;
            RCLCPP_INFO_STREAM(this->get_logger(), "params: " << fp_params);
            cv::aruco::DetectorParameters detectorParams;
            cv::FileStorage fs(fp_params, cv::FileStorage::WRITE);
            detectorParams.writeDetectorParameters(fs);
        }
        rclcpp::shutdown(nullptr, "Execute End");
    }


    NodeCamera::NodeCamera(const rclcpp::NodeOptions &opt)
        : rclcpp::Node("dog_aruco_camera", opt),
          serial(this) {
        std::filesystem::path dir = ament_index_cpp::get_package_share_directory("rc24_dog_aruco");
        RCLCPP_INFO_STREAM(this->get_logger(), "Init " << this->get_name());

        dictionary_ = (cv::aruco::getPredefinedDictionary(cv::aruco::DICT_4X4_50));
        detectorParams_ = cv::aruco::DetectorParameters();
        std::filesystem::path fp_params = declare_parameter("params", "");
        if (!fp_params.empty()) {
            fp_params = dir / fp_params;
            CV_Assert(std::filesystem::exists(fp_params));
            cv::FileStorage fs(fp_params, cv::FileStorage::READ);
            detectorParams_.readDetectorParameters(fs.root());
        }
        detector_ = cv::aruco::ArucoDetector(dictionary_, detectorParams_);

        const double markerLength = declare_parameter("markerLength", 0.20);
        markerObjPoints_.emplace_back(-markerLength / 2., markerLength / 2., 0.);
        markerObjPoints_.emplace_back(markerLength / 2., markerLength / 2., 0.);
        markerObjPoints_.emplace_back(markerLength / 2., -markerLength / 2., 0.);
        markerObjPoints_.emplace_back(-markerLength / 2., -markerLength / 2., 0.);

        initMarker(markerLength);

        marker_pub = this->create_publisher<visualization_msgs::msg::MarkerArray>("/rc24/dog_aruco/marker", 10);

        sub_img = this->create_subscription<ifr_interface::msg::BayerImage>(
                "/image_bayer/image", rclcpp::SensorDataQoS(),
                std::bind(&NodeCamera::image_input, this, std::placeholders::_1));
        pub_img_back = this->create_publisher<ifr_interface::msg::CommonPtr>("image_bayer/return_ptr", 10);
        sub_cam_info = this->create_subscription<sensor_msgs::msg::CameraInfo>(
                "/image_bayer/camera_info", rclcpp::SensorDataQoS(),
                [this](sensor_msgs::msg::CameraInfo::SharedPtr cam) {
                    RCLCPP_INFO(this->get_logger(), "Received camera infos");
                    cameraMatrix = cv::Mat(3, 3, CV_64F, const_cast<double *>(cam->k.data())).clone();
                    distCoeffs = cv::Mat(1, 5, CV_64F, const_cast<double *>(cam->d.data())).clone();
                    sub_cam_info.reset();
                });
        RCLCPP_INFO_STREAM(this->get_logger(), "Success inited " << this->get_name());
    }
    struct CompareDistance {
        bool operator()(const packet::PkgTag &a, const packet::PkgTag &b) const {
            if (a.id == b.id) return false;
            if (a.distance != b.distance)
                return a.distance < b.distance;
            return a.id < b.id;
        }
    };
    void NodeCamera::image_input(const ifr_interface::msg::BayerImage::SharedPtr msg) {
        cv::Mat raw(msg->height, msg->width, CV_8UC1, reinterpret_cast<void *>(msg->data));
        cv::Mat src;
        cv::cvtColor(raw, src, cv::COLOR_BayerRG2BGR);
        pub_img_back->publish(ifr_interface::msg::CommonPtr{}.set__ptr(msg->data));
        if (sub_cam_info) return;// 没有相机参数, 忽略


        std::vector<int> ids;
        std::vector<std::vector<cv::Point2f>> corners, rejected;

        // detect markers and estimate pose
        detector_.detectMarkers(src, corners, ids, rejected);
        size_t nMarkers = corners.size();
        cv::Vec3d rvec, tvec;
        cv::Matx33d rmat;
        double yaw, dis;
        std::set<packet::PkgTag, CompareDistance> tags;
        marker.header = msg->header;
        marker.id = 0;
        markers.markers.clear();
        RCLCPP_INFO_STREAM_THROTTLE(this->get_logger(), *this->get_clock(), 1e3, "Found0: " << nMarkers << ", ");
        std_msgs::msg::Float32MultiArray visual_euler;
        if (!ids.empty()) {
            // Calculate pose for each marker
            for (size_t i = 0; i < nMarkers; i++) {
                cv::solvePnP(markerObjPoints_, corners.at(i), cameraMatrix, distCoeffs, rvec, tvec);
                cv::Rodrigues(rvec, rmat);
                calcYawAndVisual(rmat, tvec, marker, yaw, dis);
                RCLCPP_INFO_STREAM_THROTTLE(this->get_logger(), *this->get_clock(), 1e3, "tag: " << ids[i] << ", yaw: " << yaw << '(' << (yaw / M_PI * 180) << "), dis: " << dis);
                marker.id = i;
                marker.text = "idx: " + std::to_string(ids[i]);
                markers.markers.emplace_back(marker);
                tags.emplace(uint8_t(ids[i]), float(yaw), float(dis));
            }
        }
        {
            size_t i = 0;
            for (auto &tag: tags) {
                send_pkg.tags[i++] = tag;
                if (i >= send_pkg.tags.size()) break;
            }
        }
        for (size_t i = tags.size(); i < send_pkg.TagN; ++i) send_pkg.tags[i].reset();
        send_pkg.finish();
        serial.writeData(send_pkg);
        marker_pub->publish(markers);
        RCLCPP_INFO_STREAM_THROTTLE(this->get_logger(), *this->get_clock(), 1000, "Found: " << tags.size() << " it, data = " << serial.toHex(send_pkg));
    }
    void NodeCamera::calcYawAndVisual(const cv::Matx33d &rmat, const cv::Vec3d &tvec, visualization_msgs::msg::Marker &marker, double &yaw, double &dis) {
        tf2::Matrix3x3 mat{
                rmat(0, 0), rmat(0, 1), rmat(0, 2),
                rmat(1, 0), rmat(1, 1), rmat(1, 2),
                rmat(2, 0), rmat(2, 1), rmat(2, 2)};
        tf2::Quaternion quaternion;
        mat.getRotation(quaternion);

        // to visual
        marker.pose.position.x = tvec(0);
        marker.pose.position.y = tvec(1);
        marker.pose.position.z = tvec(2);
        marker.pose.orientation = tf2::toMsg(quaternion);

        // to yaw
        yaw = std::atan2(tvec(0), tvec(2));

        // to distance
        dis = cv::norm(tvec);
    }
    void NodeCamera::initMarker(double markerLength) {
        marker.ns = "aruco";
        marker.id = 0;
        marker.lifetime.sec = 1;
        marker.type = visualization_msgs::msg::Marker::CUBE;
        marker.action = visualization_msgs::msg::Marker::ADD;

        // 设定marker尺寸
        marker.scale.x = markerLength;
        marker.scale.y = markerLength;
        marker.scale.z = 0.1;

        // 设定颜色和透明度
        marker.color.r = 1.0f;
        marker.color.g = 1.0f;
        marker.color.b = 1.0f;
        marker.color.a = 1.0f;
    }
}// namespace rc24_dog_aruco

// Register node as a component
#include "rclcpp_components/register_node_macro.hpp"
RCLCPP_COMPONENTS_REGISTER_NODE(rc24_dog_aruco::NodeCamera)
RCLCPP_COMPONENTS_REGISTER_NODE(rc24_dog_aruco::NodeExport)