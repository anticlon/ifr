/// 版权所有: 北方工业大学 IFR 实验室 DreamTeam 战队感知组
/// Copyright: North China University of Technology IFR Laboratory DreamTeam Perception Group
/// 网站(Website): https://github.com/ifr-cv
/// 创建者(Creator): ifr-nx-1 <ifr-nx-1@ncut.edu.cn>
#ifndef IFR_ROS2_RC24__PACKAGE_RC24_VOLLEYBALL__NODES__HPP
#define IFR_ROS2_RC24__PACKAGE_RC24_VOLLEYBALL__NODES__HPP
#include "ifr_common/crc.h"
#include "ifr_common/cuda_mem_mapper.hpp"
#include <camera_tools/raw_io.hpp>
#include <chrono>
#include <cstdint>
#include <cstring>
#include <foxglove_msgs/msg/detail/image_marker_array__struct.hpp>
#include <ifr_interface/msg/detail/bayer_image__struct.hpp>
#include <ifr_interface/msg/detail/common_ptr__struct.hpp>
#include <opencv2/core/mat.hpp>
#include <opencv2/cudafilters.hpp>
#include <opencv2/cudaimgproc.hpp>
#include <optional>
#include <rc_serial_lib/serial.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/compressed_image.hpp>

namespace rc24_volleyball {


    struct Ball {
        double x, y, r, D;
        cv::Mat img;
        Ball() : x(0), y(0), r(0), img(), D(0) {}// 新增：用于存储计算得到的距离 D  {}
        Ball(double x, double y, double r) : x(std::move(x)), y(std::move(y)), r(std::move(r)), img() {}
        inline void setPos(const double &x, const double &y, const double &r) {
            this->x = x;
            this->y = y;
            this->r = r;
        }
        /// @return 欧氏距离平方
        inline double distance2(const Ball &o) const {
            double _x = x - o.x;
            double _y = y - o.y;
            return _x * _x + _y * _y;
        }

        /// @brief 计算并设置距离 D
        /// @param fx 焦距
        /// @param imageSize 球体在图像中的大小（例如，直径的像素数）
        void calculateAndSetDistance(double fx, double ball) {
            // 假设 imageSize 是球体直径的像素表示
            if (r > 0) {
                D = fx * (ball / (2 * r));// 计算距离 D
            } else {
                D = 0;// 如果半径为 0，则距离无意义
            }
        }

        /// @brief 设置ROI图像
        /// @param img 整个图像
        void setROI(const cv::Mat &img);
        double calculateD() const;
    };

#pragma pack(1)
    struct Pkg {
        static constexpr const uint8_t HEAD = 0x5D;
        using CRC = crc::CRC16;
        uint8_t head = HEAD;
        double x, y, D;
        CRC::crcT crc;
        Pkg() : x(0), y(0), D(0), crc(0) {}
        Pkg(double x, double y, double D) : x(x), y(y), D(D) {
            CRC::set_crcT(this);
        }
        inline void set(double x, double y, double D) {
            this->head = HEAD;
            this->x = x;
            this->y = y;
            this->D = D;
            CRC::set_crcT(this);
        }
        inline void set(const Ball &b) {
            this->set(b.x, b.y, b.D);
        }
    };
#pragma pack()

    class NodeCamera : public rclcpp::Node {
        using ImgIO = daheng_camera::RawIO;
        ImgIO imgio;
        void image_input(const ImgIO::Img::SharedPtr msg, ImgIO::BackFunc back);
        /// @brief 比较两个球的相似度
        /// @details 只比较两个球roi的直方图分数
        /// @return 越小的值越相似
        double cmpBall(const Ball &b1, const Ball &b2);


        std::optional<Ball> lst_ball;


        rc_serial_lib::SerialPort serial;
        Pkg send_pkg;

        rclcpp::Subscription<ifr_interface::msg::BayerImage>::SharedPtr sub_img;
        rclcpp::Publisher<ifr_interface::msg::CommonPtr>::SharedPtr pub_img_back;

        rclcpp::Publisher<foxglove_msgs::msg::ImageMarkerArray>::SharedPtr pub_detect_marker;//发布者 消息类型 指针
        foxglove_msgs::msg::ImageMarkerArray msg_detect_marker;

        rclcpp::Publisher<sensor_msgs::msg::CompressedImage>::SharedPtr pub_visual_img_edge; //发布者 边缘图
        rclcpp::Publisher<sensor_msgs::msg::CompressedImage>::SharedPtr pub_visual_img_edge1;//发布者 边缘图
        sensor_msgs::msg::CompressedImage msg_visual_img_edge;
        sensor_msgs::msg::CompressedImage msg_visual_img_edge1;
        struct HandlerCtx {
            //模糊
            int blurSize = -1;
            cv::Ptr<cv::cuda::Filter> blurFilter;

            //边缘
            double canny_t1;
            double canny_t2;
            int canny_size;
            bool canny_L2;
            cv::Ptr<cv::cuda::CannyEdgeDetector> canny;

            //霍夫圆
            double hc_dp;
            double hc_minDist;
            int hc_canny;
            int hc_votes;
            int hc_min;
            int hc_max;
            int hc_size;
            cv::Ptr<cv::cuda::HoughCirclesDetector> hc;
            cv::cuda::GpuMat hc_d_circles;
            std::vector<cv::Vec3f> hc_circles;
        } hctx;
        cv::cuda::Stream streamHSV, streamResult;
        cv::cuda::GpuMat frame, frameSm, FrameGray, FrameHsv, FrameBlur, FrameEdge;
        cv::Mat FrameHsvCPU;
        ifr_common::MemMapPool mem_pool;

        std::chrono::steady_clock::time_point lst_debug_time;


        /// @brief 圆检测参数
        struct CircleDetectParams {
            int minDist = 30;    // 最小距离
            int param1 = 200;    // Canny边缘检测高阈值  # 保持和和前面Canny的阈值一致
            int param2 = 15;     // Hough变换高阈值
            int minRadius = 20;  // 最小半径
            int maxRadius = 100; // 最大半径
            double resize = 0.25;//缩放大小
            double hist_score = 28.0;
            double fx = 648.0;
            double ball = 22.0;
        } cdp_;

    public:
        NodeCamera(const rclcpp::NodeOptions &opt = rclcpp::NodeOptions());
    };
}// namespace rc24_volleyball
#endif// IFR_ROS2_RC24__PACKAGE_RC24_VOLLEYBALL__NODES__HPP
