#ifndef IFR_ROS2_RC24_WHITE_LINE_DETECT_NODE_HPP
#define IFR_ROS2_RC24_WHITE_LINE_DETECT_NODE_HPP
#include "ifr_common/crc.h"
#include "packet.hpp"
#include "rclcpp/rclcpp.hpp"
#include <Eigen/Dense>
#include <camera_tools/raw_io.hpp>
#include <filesystem>
#include <foxglove_msgs/msg/detail/image_marker_array__struct.hpp>
#include <ifr_interface/msg/bayer_image.hpp>
#include <ifr_interface/msg/common_ptr.hpp>
#include <iostream>
#include <map>
#include <opencv2/core.hpp>
#include <opencv2/highgui/highgui.hpp>
#include <opencv2/imgproc/imgproc.hpp>
#include <opencv2/opencv.hpp>
#include <rc_serial_lib/serial.hpp>
#include <rclcpp/node.hpp>
#include <sensor_msgs/msg/compressed_image.hpp>
using namespace std;
using namespace cv;
using namespace Eigen;
#pragma comment(lib, "opencv_world470d.lib")
namespace rc24_white_line_detect {

    class White : public rclcpp::Node {
    private:
        using ImgIO = daheng_camera::RawIO;
        ImgIO imgio;
        Eigen::VectorXd ployfit(Eigen::VectorXd &x, Eigen::VectorXd &y, int degree);
        void vector_add(Eigen::VectorXd &x, Eigen::VectorXd &y, cv::Vec4i &l);
        void Image_processing(Mat &image, vector<Vec4i> &lines);                                                     //图像预处理
        void merge(vector<Vec4i> &lines, cv::Mat &result_image, const ifr_interface::msg::BayerImage::SharedPtr msg);//多余白线合并
        void color_mask(Mat &image);                                                                                 //hsv筛选
        bool find_same_slop(std::vector<double> &slop, double &k, cv::Vec4i &l, std::unordered_map<double, Eigen::VectorXd> &x,
                            std::unordered_map<double, Eigen::VectorXd> &y);
        rc_serial_lib::SerialPort serial;
        packet::Pkg send_pkg;
        rclcpp::Subscription<ifr_interface::msg::BayerImage>::SharedPtr sub_img;//订阅相机
        rclcpp::Publisher<sensor_msgs::msg::CompressedImage>::SharedPtr pub_visual_img_result;
        sensor_msgs::msg::CompressedImage msg_visual_img_result;
        void image_input(const ifr_interface::msg::BayerImage::SharedPtr msg);

        double image_middle_col;
        /// @brief 白线检测参数
        struct LinedetectParams {
            int h_low = 12;           //hsv色相最小值
            int h_high = 120;         //hsv色相最大值
            int threshold_value = 100;//二值化阈值
            /*霍夫变换中参数*/
            double minLineLength = 100.0;//最小直线长度
            double maxLineGap = 100.0;   //最大直线间距

        } ldp;

    public:
        White(const rclcpp::NodeOptions &opt = rclcpp::NodeOptions());//创建构造函数
    };
}// namespace rc24_white_line_detect
#endif
