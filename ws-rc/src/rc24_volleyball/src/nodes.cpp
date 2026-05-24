/// 版权所有: 北方工业大学 IFR 实验室 DreamTeam 战队感知组
/// Copyright: North China University of Technology IFR Laboratory DreamTeam Perception Group
/// 网站(Website): https://github.com/ifr-cv
/// 创建者(Creator): ifr-nx-1 <ifr-nx-1@ncut.edu.cn>
#include "rc24_volleyball/nodes.hpp"
#include "rc_serial_lib/serial.hpp"
#include <chrono>
#include <limits>
#include <opencv2/core/base.hpp>
#include <opencv2/core/cuda.hpp>
#include <opencv2/core/types.hpp>
#include <opencv2/cudaimgproc.hpp>
#include <opencv2/cudawarping.hpp>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>
#include <optional>
#include <queue>
#include <rcl_interfaces/msg/detail/floating_point_range__struct.hpp>
#include <rcl_interfaces/msg/detail/integer_range__struct.hpp>
#include <rcl_interfaces/msg/detail/parameter_descriptor__struct.hpp>
#include <rclcpp/logging.hpp>
#include <rclcpp/parameter_value.hpp>
#include <rclcpp/qos.hpp>
#include <sensor_msgs/msg/detail/compressed_image__struct.hpp>

namespace rc24_volleyball {

    void Ball::setROI(const cv::Mat &img) {
        cv::Rect roi(x - r, y - r, 2 * r, 2 * r);
        roi &= cv::Rect{0, 0, img.cols, img.rows};
        this->img = img(roi).clone();
    }

    NodeCamera::NodeCamera(const rclcpp::NodeOptions &opt)
        : rclcpp::Node("volleyball_camera", opt), serial(this), mem_pool(this->get_logger().get_child("mem_pool")) {
        RCLCPP_INFO_STREAM(this->get_logger(), "Init " << this->get_name());

        auto declare_int = [this](std::string name, int v, int64_t min, int64_t max, uint64_t step, std::string description, bool read_only) {
            rcl_interfaces::msg::ParameterDescriptor desc;
            desc.description = description;
            desc.read_only = read_only;
            desc.integer_range.push_back(rcl_interfaces::msg::IntegerRange{}.set__from_value(min).set__to_value(max).set__step(step));
            this->declare_parameter(name, v, desc);
        };

        auto declare_double = [this](std::string name, double v, double min, double max, double step, std::string description, bool read_only) {
            rcl_interfaces::msg::ParameterDescriptor desc;
            desc.description = description;
            desc.read_only = read_only;
            desc.floating_point_range.push_back(rcl_interfaces::msg::FloatingPointRange{}.set__from_value(min).set__to_value(max).set__step(step));
            this->declare_parameter(name, v, desc);
        };

        declare_int("blur.size", 3, 1, 15, 2, "handler val: blur size", false);
        declare_double("canny.t1", 3, -1, 256, 0, "handler val: canny t1", false);
        declare_double("canny.t2", 3, -1, 256, 0, "handler val: canny t2", false);
        declare_int("canny.size", 3, 3, 15, 2, "handler val: canny size", false);
        this->declare_parameter("canny.L2", false, rcl_interfaces::msg::ParameterDescriptor{}.set__description("handler val: canny L2").set__read_only(false));

        declare_double("hc.dp", 2.0, 1e-6, 10, 0, "handler val: HoughCircle dp", false);
        declare_double("hc.minDist", 60, 0, 1e4, 0, "handler val: HoughCircle minDist", false);
        declare_int("hc.canny", 200, 0, 256, 0, "handler val: HoughCircle cannyThreshold", false);
        declare_int("hc.votes", 20, 0, 1e3, 0, "handler val: HoughCircle votesThreshold", false);
        declare_int("hc.min", 20, 0, 1e4, 0, "handler val: HoughCircle minRadius", false);
        declare_int("hc.max", 250, 0, 1e4, 0, "handler val: HoughCircle maxRadius", false);
        declare_int("hc.size", 4096, 1, 1e5, 0, "handler val: HoughCircle maxCircles", false);


        cdp_.hist_score = this->declare_parameter("hist_score", 28.0, rcl_interfaces::msg::ParameterDescriptor{}                     //
                                                                              .set__description("circle detect params, resize scale")//
                                                                              .set__read_only(false));


        // 发布者初始化
        // 创建了一个名为pub_detect_marker的发布者，其主题为/rc24_volleyball/visual/marker/detect，消息类型为foxglove_msgs::msg::ImageMarkerArray，使用rclcpp::SensorDataQoS()进行QoS设置

        pub_detect_marker = this->create_publisher<foxglove_msgs::msg::ImageMarkerArray>("/rc24_volleyball/visual/marker/detect", rclcpp::SensorDataQoS());
        pub_visual_img_edge = this->create_publisher<sensor_msgs::msg::CompressedImage>("/rc24_volleyball/visual/img/edge", rclcpp::SensorDataQoS());

        imgio.init(this, std::bind(&NodeCamera::image_input, this, std::placeholders::_1, std::placeholders::_2));

        RCLCPP_INFO_STREAM(this->get_logger(), "Inited " << this->get_name());


        // 发布轮廓图像数据
        pub_visual_img_edge1 = this->create_publisher<sensor_msgs::msg::CompressedImage>("/rc24_volleyball/visual/img/edge1", rclcpp::SensorDataQoS());
        // 订阅原始图像数据
        //     subscription_ = this->create_subscription<sensor_msgs::msg::Image>(
        //             "/rc24_volleyball/visual/img/raw", 10,
        //             std::bind(&ContourPublisher::image_callback, this, std::placeholders::_1));
    }

    // 将cv::Mat转换为压缩图像
    void imgCV2ROS(const cv::Mat &cv, const std_msgs::msg::Header &header, sensor_msgs::msg::CompressedImage &ros) {
        ros.data.clear();
        cv::imencode(".jpg", cv, ros.data);
        ros.format = "jpeg";
        ros.header = header;
    }

    void NodeCamera::image_input(const ImgIO::Img::SharedPtr msg, ImgIO::BackFunc back) {
        std::queue<std::pair<std::string, rclcpp::Time>> __time_points;
#define TIME_POINT(name)                      \
    __time_points.emplace(name, this->now()); \
    if (debug_tick) RCLCPP_INFO_STREAM(this->get_logger(), "checkpoint: " << name);
#define TIME_D(a, b) #a "~:" #b << ((b - a).seconds() * 1e3) << "ms, " <<

        auto handler_start = this->now();
        if (!imgio.hasCameraInfo()) {
            RCLCPP_INFO_STREAM(this->get_logger(), "No Camera Info, Skip.");
            back();
            return;
        }
        auto now_steay = std::chrono::steady_clock::now();
        auto debug_tick = (now_steay - lst_debug_time) > std::chrono::seconds(1);
        if (debug_tick) {
            lst_debug_time = now_steay;
        }
        TIME_POINT("start");
        CV_Assert(msg);
        CV_Assert(msg->data);
        const uint rawH = msg->height, rawW = msg->width;
        CV_Assert(rawH > 0 && rawW > 0);
        cv::Mat raw(rawH, rawW, CV_8UC1, reinterpret_cast<void *>(msg->data));
        cv::cuda::GpuMat gpu_raw = mem_pool.shareToGPU(raw);
        TIME_POINT("CUDA");

        cv::cuda::cvtColor(gpu_raw, frame, cv::COLOR_BayerRG2BGR);
        back();
        TIME_POINT("toGBR");


        if (cdp_.resize < 1) {
            cv::cuda::resize(frame, frameSm, cv::Size{}, cdp_.resize, cdp_.resize);
        } else {
            frameSm = frame;
        }
        TIME_POINT("resize");


        mem_pool.malloc(FrameHsvCPU, FrameHsv, frameSm.size(), frameSm.type());
        cv::cuda::cvtColor(frameSm, FrameHsv, cv::COLOR_BGR2HSV, 0, streamHSV);//async
        //toHSV


        cv::cuda::cvtColor(frameSm, FrameGray, cv::COLOR_BGR2GRAY);
        TIME_POINT("toGRAY");


        {
            auto blur_size = this->get_parameter("blur.size").as_int();
            if (blur_size > 1) {
                if (hctx.blurSize != blur_size || !hctx.blurFilter) {
                    RCLCPP_INFO_STREAM(this->get_logger(), "blur: createGaussianFilter: size = " << blur_size);
                    hctx.blurFilter = cv::cuda::createGaussianFilter(FrameGray.type(), FrameGray.type(), cv::Size(blur_size, blur_size), 0);
                    hctx.blurSize = blur_size;
                }
                hctx.blurFilter->apply(FrameGray, FrameBlur);
            } else {
                FrameBlur = FrameGray;
            }
        }
        TIME_POINT("blur1");


        {
            auto canny_t1 = this->get_parameter("canny.t1").as_double();
            auto canny_t2 = this->get_parameter("canny.t2").as_double();
            auto canny_size = this->get_parameter("canny.size").as_int();
            auto canny_L2 = this->get_parameter("canny.L2").as_bool();
            if (hctx.canny_t1 != canny_t1 || hctx.canny_t2 != canny_t2 || hctx.canny_size != canny_size || hctx.canny_L2 != canny_L2 || !hctx.canny) {
                RCLCPP_INFO_STREAM(this->get_logger(), "canny: createCannyEdgeDetector: t1 = " << canny_t1 << ", t2 = " << canny_t2 << ", size = " << canny_size << ", L2 = " << canny_L2);
                hctx.canny = cv::cuda::createCannyEdgeDetector(canny_t1, canny_t2, canny_size, canny_L2);
                hctx.canny_t1 = canny_t1;
                hctx.canny_t2 = canny_t2;
                hctx.canny_size = canny_size;
                hctx.canny_L2 = canny_L2;
            }
            hctx.canny->detect(FrameBlur, FrameEdge);
        }
        TIME_POINT("canny");

        // cv::Mat result_image;TODO
        // if (debug_tick)
        //     FrameEdge.download(result_image);


        {
            auto hc_dp = this->get_parameter("hc.dp").as_double();
            auto hc_minDist = this->get_parameter("hc.minDist").as_double();
            auto hc_canny = this->get_parameter("hc.canny").as_int();
            auto hc_votes = this->get_parameter("hc.votes").as_int();
            auto hc_min = this->get_parameter("hc.min").as_int();
            auto hc_max = this->get_parameter("hc.max").as_int();
            auto hc_size = this->get_parameter("hc.size").as_int();
            if (hctx.hc_dp != hc_dp || hctx.hc_minDist != hc_minDist || hctx.hc_canny != hc_canny || hctx.hc_votes != hc_votes || hctx.hc_min != hc_min || hctx.hc_max != hc_max || hctx.hc_size != hc_size || !hctx.hc) {
                RCLCPP_INFO_STREAM(this->get_logger(), "hc: createHoughCirclesDetector: dp = " << hc_dp << ", minDist = " << hc_minDist << ", canny = " << hc_canny << ", votes = " << hc_votes << ", min = " << hc_min << ", max = " << hc_max << ", size = " << hc_size);
                hctx.hc = cv::cuda::createHoughCirclesDetector(hc_dp, hc_minDist, hc_canny, hc_votes, hc_min, hc_max, hc_size);
                hctx.hc_dp = hc_dp;
                hctx.hc_minDist = hc_minDist;
                hctx.hc_canny = hc_canny;
                hctx.hc_votes = hc_votes;
                hctx.hc_min = hc_min;
                hctx.hc_max = hc_max;
                hctx.hc_size = hc_size;
            }
            hctx.hc->detect(FrameEdge, hctx.hc_d_circles);
            hctx.hc_circles.resize(hctx.hc_d_circles.cols);
            cv::Mat h_circles(1, hctx.hc_d_circles.cols, CV_32FC3, &hctx.hc_circles[0]);
            hctx.hc_d_circles.download(h_circles);
        }
        auto &circles = hctx.hc_circles;
        TIME_POINT("hough");

        auto hist_score_threshold = this->get_parameter("hist_score").as_double();

        streamHSV.waitForCompletion();
        TIME_POINT("toHSV");

        bool has_ball = false;
        if (lst_ball) {
            const auto lstBall = *lst_ball;
            auto &bestBall = lst_ball;
            Ball tmpBall;
            TIME_POINT("enFind");
            for (const auto &c: circles) {
                const double x = c[0], y = c[1], r = c[2];
                tmpBall.setPos(x, y, r);
                // tmpBall.setROI(FrameHsvCPU);
                // auto score = cmpBall(lstBall, tmpBall);
                // if (score >= hist_score_threshold) continue;

                if (!has_ball) {
                    bestBall = tmpBall;
                    has_ball = true;
                } else if (tmpBall.distance2(lstBall) < bestBall->distance2(lstBall)) {
                    bestBall = tmpBall;
                }
                // RCLCPP_INFO_STREAM(this->get_logger(), "2");
            }
            TIME_POINT("exFind");
        } else {
            double maxR = -1;
            for (const auto &c: circles) {
                const double x = c[0], y = c[1], r = c[2];
                if (maxR < r) {
                    lst_ball = {x, y, r};
                    maxR = r;
                }
            }
            cv::Mat mat;
            FrameEdge.download(mat);
            cv::cvtColor(mat, mat, cv::COLOR_GRAY2BGR);
            cv::circle(mat, cv::Point2i(lst_ball->x, lst_ball->y), lst_ball->r, {255, 0, 255}, 2,
                       lst_ball->r > 500 ? cv::LINE_8 : cv::LINE_AA);
            std::cout << "/home/ifr/ifr-ros2/ws-rc24/src/rc24_volleyball/a.png " << mat.size() << std::endl;
            cv::imwrite("/home/ifr/ifr-ros2/ws-rc24/src/rc24_volleyball/a.png", mat);

            if (lst_ball) {
                has_ball = true;
            }
        }
        TIME_POINT("find");


        auto handler_end = this->now();
        std::ostringstream oss;
        {
            auto lst = __time_points.front().second;
            __time_points.pop();
            while (!__time_points.empty()) {
                auto &[name, now] = __time_points.front();
                __time_points.pop();
                oss << name << ": " << ((now - lst).seconds() * 1e3) << "ms, ";
                lst = now;
            }
        }
        RCLCPP_INFO_STREAM_THROTTLE(this->get_logger(), *this->get_clock(), 1e3, "Found: " << circles.size() << ", handler total cost time: " << (handler_end - handler_start).seconds() << " s, "//
                                                                                           << "delay: " << (handler_end - msg->header.stamp).seconds() << " s, detail: " << oss.str());


        if (!has_ball) return;// 如果没有检测到球则直接返回
        CV_Assert(lst_ball);

        //const auto &bestBall = *lst_ball;
        auto &bestBall = *lst_ball;
        bestBall.calculateAndSetDistance(cdp_.fx, cdp_.ball);
        send_pkg.set(bestBall);
        serial.writeData(send_pkg);
        if (pub_detect_marker->get_subscription_count() > 0) {

            auto &arr = msg_detect_marker;
            arr.markers.clear();
            arr.markers.reserve(circles.size() + 1);
            visualization_msgs::msg::ImageMarker marker;
            marker.header = msg->header;
            marker.type = visualization_msgs::msg::ImageMarker::CIRCLE;// 设置为圆形

            marker.ns = "detect_circle";// 设置命名空间
            marker.id = 0;
            marker.outline_color.r = 1.0;// 红色通道
            marker.outline_color.g = 0.0;// 绿色通道
            marker.outline_color.b = 0.0;// 蓝色通道
            marker.outline_color.a = 0.5;// 不透明通道
            for (const auto &c: circles) {
                const double x = c[0], y = c[1], r = c[2];
                // 设置椭圆的中心坐标
                marker.position.x = x / cdp_.resize;
                marker.position.y = y / cdp_.resize;
                // 设置椭圆在X和Y方向上的半径
                marker.scale = 2 * r / cdp_.resize;
                arr.markers.emplace_back(marker);
                ++marker.id;
            }
            marker.ns = "ball";// 设置命名空间
            marker.id = 0;
            marker.outline_color.r = 0.0;// 红色通道
            marker.outline_color.g = 0.0;// 绿色通道
            marker.outline_color.b = 1.0;// 蓝色通道
            marker.outline_color.a = 0.8;// 不透明通道
            marker.position.x = bestBall.x;
            marker.position.y = bestBall.y;
            //marker.scale = bestBall.r / cdp_.resize;
            marker.scale = bestBall.r;
            arr.markers.emplace_back(marker);
            pub_detect_marker->publish(arr);
        }
        if (pub_visual_img_edge->get_subscription_count() > 0 && debug_tick) {
            cv::Mat mat;
            FrameEdge.download(mat);
            // cv::cvtColor(mat, mat, cv::COLOR_GRAY2BGR);
            // streamResult.waitForCompletion();
            // for (size_t i = 0; i < circles.size(); i++) {
            //     cv::Vec3i c = circles[i];
            //     cv::circle(mat, cv::Point(c[0], c[1]), c[2], cv::Scalar(0, 0, 255), 3, cv::LINE_AA);// 绾㈣壊鍦嗚竟
            //     // cv::circle(result_image, cv::Point(c[0], c[1]), 2, cv::Scalar(0, 255, 0), 3, cv::LINE_AA);   // 画圆心
            // }
            // imgCV2ROS(result_image, msg->header, msg_visual_img_edge);

            imgCV2ROS(mat, msg->header, msg_visual_img_edge);

            pub_visual_img_edge->publish(msg_visual_img_edge);
        }
        if (pub_visual_img_edge1->get_subscription_count() > 0 && debug_tick) {

            // cv::cvtColor(mat, mat, cv::COLOR_GRAY2BGR);
            // streamResult.waitForCompletion();
            // for (size_t i = 0; i < circles.size(); i++) {
            //     cv::Vec3i c = circles[i];
            //     cv::circle(mat, cv::Point(c[0], c[1]), c[2], cv::Scalar(0, 0, 255), 3, cv::LINE_AA);// 绾㈣壊鍦嗚竟
            //     // cv::circle(result_image, cv::Point(c[0], c[1]), 2, cv::Scalar(0, 255, 0), 3, cv::LINE_AA);   // 画圆心
            // }
            // imgCV2ROS(result_image, meader, msg_visual_img_edge);
            cv::Mat mat;
            FrameEdge.download(mat);
            imgCV2ROS(mat, msg->header, msg_visual_img_edge1);

            pub_visual_img_edge1->publish(msg_visual_img_edge1);
        }
        RCLCPP_INFO_STREAM_THROTTLE(this->get_logger(), *this->get_clock(), 1e3, "Sended");


        // TODO 婵炴垶鎸昏ぐ鍐亹濞戙垺鏅搁柨鐕傛嫹????
    }

    double NodeCamera::cmpBall(const Ball &b1, const Ball &b2) {


        // Quantize the hue to 30 levels
        const int hbins = 30;
        const int histSize[] = {hbins};
        // hue varies from 0 to 179, see cvtColor
        const float hranges[] = {0, 179};
        const float *ranges[] = {hranges};
        // we compute the histogram from the 0-th channels
        const int channels[] = {0};
        cv::Mat hist1, hist2;
        cv::calcHist(&b1.img, 1, channels, cv::noArray(),
                     hist1, 1, histSize, ranges, true, false);
        cv::calcHist(&b2.img, 1, channels, cv::noArray(),
                     hist2, 1, histSize, ranges, true, false);

        //较低的结果表示较高的相似度
        double score = cv::compareHist(hist1, hist2, cv::HISTCMP_BHATTACHARYYA);
        return score;
    }


}// namespace rc24_volleyball
#include "rclcpp_components/register_node_macro.hpp"
RCLCPP_COMPONENTS_REGISTER_NODE(rc24_volleyball::NodeCamera)