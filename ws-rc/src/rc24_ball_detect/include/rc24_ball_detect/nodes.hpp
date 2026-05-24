/// 版权所有: 北方工业大学 IFR 实验室 DreamTeam 战队感知组
/// Copyright: North China University of Technology IFR Laboratory DreamTeam Perception Group
/// 网站(Website): https://github.com/ifr-cv
/// 创建者(Creator): yuanlu <2573580691@qq.com>
#ifndef IFR_ROS2_RC24__PACKAGE_RC24_BALL_DETECT__NODES__HPP
#define IFR_ROS2_RC24__PACKAGE_RC24_BALL_DETECT__NODES__HPP

#include "rc24_ball_detect/inference/inference.hpp"
#include "rc24_ball_detect/packet.hpp"
#include "rc24_ball_detect/color_detect.hpp"
#include "sensor_msgs/msg/camera_info.hpp"
#include <cstddef>
#include <cstdint>
#include <foxglove_msgs/msg/image_marker_array.hpp>
#include <ifr_interface/msg/bayer_image.hpp>
#include <ifr_interface/msg/common_ptr.hpp>
#include <mutex>
#include <optional>
#include <rc_serial_lib/serial.hpp>
#include <rclcpp/node.hpp>
#include <rclcpp/node_options.hpp>
#include <rclcpp/subscription.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <serial/serial.h>

#define YUANLU_STRINGIFY(x) #x
#define YUANLU_TOSTRING(x) YUANLU_STRINGIFY(x)
#define YUANLU_ASSERT_ERROR(msg) throw std::logic_error(std::string("Assertion failed: ") + msg + ", at " + __FILE__ + ":" YUANLU_TOSTRING(__LINE__))
#define YUANLU_NOTNULL(expr) \
    ((expr) ? (expr) : YUANLU_ASSERT_ERROR(#expr " must not be null"))

#define YUANLU_ASSERT(expr, msg)               \
    do {                                       \
        if (!(expr)) YUANLU_ASSERT_ERROR(msg); \
    } while (0)
namespace rc24_ball_detect {
    class NodeImg : public rclcpp::Node {
    public:
        NodeImg(const rclcpp::NodeOptions &opt = rclcpp::NodeOptions());
    };
    class NodeVideo : public rclcpp::Node {
    public:
        NodeVideo(const rclcpp::NodeOptions &opt = rclcpp::NodeOptions());
    };
    class NodeCamera : public rclcpp::Node {
        rclcpp::Subscription<ifr_interface::msg::BayerImage>::SharedPtr sub_img;             ///< 相机数据
        rclcpp::Subscription<sensor_msgs::msg::CameraInfo>::SharedPtr sub_cam_info;          ///< 相机参数
        rclcpp::Publisher<ifr_interface::msg::CommonPtr>::SharedPtr pub_img_back;            ///< 相机返还
        rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr pub_raw_img;                   ///< 原始图像
        rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr pub_detect_img;                ///< 检测图像
        rclcpp::Publisher<foxglove_msgs::msg::ImageMarkerArray>::SharedPtr pub_detect_marker;///< 检测标记
        rc24_ball_detect::yolo::Inference::UniquePtr yolo;                                   ///< yolo识别


        std::vector<ColorDetect::Infos> balls_infos;
        /// 图像输入
        void image_input(const ifr_interface::msg::BayerImage::SharedPtr msg);
        //计算最大值的球
        int select_ball(const std::vector<ColorDetect::Infos>& balls, double tolerance);
        //画框
        foxglove_msgs::msg::ImageMarkerArray draw_box(foxglove_msgs::msg::ImageMarkerArray ima, cv::Scalar color, cv::Mat mat, const rc24_ball_detect::yolo::Detection detection, const char * className, size_t marker_id);

        std::array<double, 9> cameraMatrix;
        std::vector<double> distCoeffs;

        ball_place set_ball_data;
        colour_data need_data;
        double img_width;

        rc_serial_lib::SerialPort serial_port;


        template<class T>
        class Pool {
            using TaskIdx = rc24_ball_detect::yolo::Inference::DetectWorker::TaskIdx;
            std::queue<std::pair<TaskIdx, T>> queue;
            std::mutex mtx;

        public:
            void add(const TaskIdx &idx, const T &t) {
                std::scoped_lock lock(mtx);
                queue.emplace(idx, t);
            }
            void add(const TaskIdx &idx, T &&t) {
                std::scoped_lock lock(mtx);
                queue.emplace(idx, std::move(t));
            }
            [[nodiscard]] std::optional<T> take(const TaskIdx &idx) {
                std::scoped_lock lock(mtx);
                while (!queue.empty()) {
                    auto &data = queue.front();
                    if (data.first > idx) break;
                    queue.pop();
                    if (data.first == idx) return data.second;
                }
                return {};
            }
        };

        Pool<std_msgs::msg::Header> img_info;

    public:
        NodeCamera(const rclcpp::NodeOptions &opt = rclcpp::NodeOptions());
    };
}// namespace rc24_ball_detect
#endif// IFR_ROS2_RC24__PACKAGE_RC24_BALL_DETECT__NODES__HPP
