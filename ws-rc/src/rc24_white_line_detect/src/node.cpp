#include "rc24_white_line_detect/node.hpp"
#include <cmath>
#include <filesystem>
#include <opencv2/core/mat.hpp>
#include <opencv2/imgproc.hpp>
#include <rc_serial_lib/serial.hpp>
#include <rcl_interfaces/msg/detail/list_parameters_result__builder.hpp>
#include <rclcpp/node.hpp>
#include <string>
#include <vector>
using namespace rc24_white_line_detect;
using EigenVector = std::vector<Eigen::VectorXd>;
#define EigenVectorType EigenVector


White::White(const rclcpp::NodeOptions &opt) : rclcpp::Node("white_line_detect", opt), serial(this) {

    ldp.h_low = this->declare_parameter("ldp.h_low", 12, rcl_interfaces::msg::ParameterDescriptor{}.set__read_only(true));
    ldp.h_high = this->declare_parameter("ldp.h_high", 120, rcl_interfaces::msg::ParameterDescriptor{}.set__read_only(true));
    ldp.threshold_value = this->declare_parameter(" ldp.threshold_value", 100, rcl_interfaces::msg::ParameterDescriptor{}.set__read_only(true));
    ldp.minLineLength = this->declare_parameter(" ldp.minLineLength", 100, rcl_interfaces::msg::ParameterDescriptor{}.set__read_only(true));
    ldp.maxLineGap = this->declare_parameter("  ldp.maxLineGap", 100, rcl_interfaces::msg::ParameterDescriptor{}.set__read_only(true));


    sub_img = this->create_subscription<ifr_interface::msg::BayerImage>(
            "/image_bayer/image", rclcpp::SensorDataQoS(),
            std::bind(&White::image_input, this, std::placeholders::_1));
    pub_visual_img_result = this->create_publisher<sensor_msgs::msg::CompressedImage>("/rc24_white_line_detect/visual/img/result", rclcpp::SensorDataQoS());
}

void White::Image_processing(Mat &image, vector<Vec4i> &lines) {


    White::image_middle_col = image.cols * 1.0 / 2;


    White::color_mask(image);

    // /* 创建掩码图像，选取ROI区域*/
    // cv::Mat mask_image = Mat::zeros(image.size(), CV_8UC1);
    // std::vector<cv::Point> pts = {cv::Point(0, image.rows), cv::Point(image.cols, image.rows), cv::Point(image.cols, image.rows / 2), cv::Point(0, image.rows / 2)};
    // std::vector<vector<cv::Point>> pts_polygon = {pts};
    // cv::fillPoly(mask_image, pts_polygon, cv::Scalar(255));
    //转灰度图
    cv::Mat gray;
    cv::cvtColor(image, gray, COLOR_BGR2GRAY);
    //二值化
    cv::Mat thresholds;
    cv::threshold(gray, thresholds, ldp.threshold_value, 255, THRESH_BINARY);
    // 腐蚀膨胀去掉小噪点
    Mat erosion;
    cv::Mat kernel1 = cv::Mat::ones(3, 3, CV_8U);
    cv::erode(thresholds, erosion, kernel1);
    cv::Mat kernel2 = cv::Mat::ones(10, 10, CV_8U);
    Mat dilation;
    cv::dilate(erosion, dilation, kernel2);
    //canny检测边缘
    Mat edges;
    Canny(erosion, edges, 0, 300);

    //bitwise_and(edges,mask_image,edges);//只取下半部分
    /*霍夫线性变换*/
    RCLCPP_INFO_STREAM(this->get_logger(), "test0");
    HoughLinesP(edges, lines, 1, CV_PI / 180, 100, ldp.minLineLength, ldp.maxLineGap);
}

/*opencv图片转ros2格式*/
void imgCV2ROS(const cv::Mat &cv, const std_msgs::msg::Header &header, sensor_msgs::msg::CompressedImage &ros) {
    ros.data.clear();
    cv::imencode(".jpg", cv, ros.data);
    ros.format = "jpeg";
    ros.header = header;
}

bool White::find_same_slop(std::vector<double> &slop, double &k, cv::Vec4i &l, std::unordered_map<double, Eigen::VectorXd> &x,
                           std::unordered_map<double, Eigen::VectorXd> &y) {

    for (size_t i = 0; i < slop.size(); i++) {
        double radian = std::atan(slop[i]) - atan(k);
        if (abs(radian) < 0.5 || abs(radian) > 2.5) {
            Eigen::VectorXd coefficent = White::ployfit(x[slop[i]], y[slop[i]], 1);

            /*根据两个直线之间的距离寻找斜率相同的直线*/
            double middle_x2 = (l[0] + l[2]) * 1.0 / 2;
            double middle_y2 = (l[1] + l[3]) * 1.0 / 2;
            double b2 = middle_y2 - coefficent[1] * middle_x2;
            double distance = std::abs(coefficent[0] - b2) / std::sqrt(coefficent[1] * coefficent[1] + 1);
            if (distance < 200) {
                k = slop[i];
                return true;
            }
        }
    }

    return false;
}


void White::vector_add(Eigen::VectorXd &x, Eigen::VectorXd &y, cv::Vec4i &l) {

    x.conservativeResize(x.size() + 2);
    x(x.size() - 2) = l[0];
    x(x.size() - 1) = l[2];
    y.conservativeResize(y.size() + 2);
    y(y.size() - 2) = l[1];
    y(y.size() - 1) = l[3];
}

Eigen::VectorXd White::ployfit(Eigen::VectorXd &x, Eigen::VectorXd &y, int degree) {
    MatrixXd A = MatrixXd::Ones(x.size(), degree + 1);
    VectorXd coeffs;

    for (int i = 1; i <= degree; i++) {
        A.col(i) = x.array().pow(i);
    }
    //利用 QR 分解求解线性方程 A * x = y，其中 y 为输入的 y 值，从而得到拟合多项式的系数。
    coeffs = A.householderQr().solve(y);
    return coeffs;
}

void White::merge(vector<Vec4i> &lines, cv::Mat &result_image, const ifr_interface::msg::BayerImage::SharedPtr msg) {
    std::unordered_map<double, Eigen::VectorXd> x;
    std::unordered_map<double, Eigen::VectorXd> y;
    std::vector<double> k_slop;
    std::vector<Eigen::VectorXd> final_coefficent;//最后的斜率和截距
    std::vector<packet::Pkgline> line_y;
    if (!lines.size()) return;
    for (size_t i = 0; i < lines.size(); i++) {
        //根据斜率进行整合
        Vec4i l = lines[i];
        if ((l[0] - l[2])) {
            double tmp_k = (l[1] - l[3]) * 1.0 / (l[0] - l[2]);

            if (k_slop.size() && White::find_same_slop(k_slop, tmp_k, l, x, y)) {
                White::vector_add(x[tmp_k], y[tmp_k], l);
            }

            else {
                Eigen::VectorXd new_x;
                Eigen::VectorXd new_y;
                White::vector_add(new_x, new_y, l);
                x.insert(make_pair(tmp_k, new_x));
                y.insert(make_pair(tmp_k, new_y));
                k_slop.push_back(tmp_k);
            }
        }
    }
    /*循环对每一条直线进行最终拟合,并画线*/
    final_coefficent.resize(k_slop.size());

    for (size_t i = 0; i < k_slop.size(); i++) {
        if (i >= send_pkg.LineN) break;
        final_coefficent[i] = White::ployfit(x[k_slop[i]], y[k_slop[i]], 1);
        double x_min = x[k_slop[i]].minCoeff();
        double x_max = x[k_slop[i]].maxCoeff();
        Point2d point_max(x_max, final_coefficent[i][1] * x_max + final_coefficent[i][0]);
        Point2d point_min(x_min, final_coefficent[i][1] * x_min + final_coefficent[i][0]);
        cv::line(result_image, point_max, point_min, Scalar(0, 0, 255), 1);
        double middle_y = (point_max.y + point_min.y) * 1.0 / 2;
        double y_value = std::abs(image_middle_col - middle_y);
        line_y.emplace_back(y_value);
        send_pkg.lines[i] = line_y[i];
    }
    /*串口发送*/
    for (size_t i = send_pkg.lines.size(); i < send_pkg.LineN; ++i) send_pkg.lines[i].reset();
    send_pkg.finish();
    serial.writeData(send_pkg);
    /*发送结果图像*/
    if (pub_visual_img_result->get_subscription_count() > 0) {
        imgCV2ROS(result_image, msg->header, msg_visual_img_result);
        pub_visual_img_result->publish(msg_visual_img_result);
    }
}


void White::color_mask(Mat &image) {
    Mat hsvimage;
    Mat images = image.clone();
    cvtColor(images, hsvimage, COLOR_BGR2HSV);

    Mat yellow_high_mask;
    Mat yellow_low_mask;

    cv::Scalar yellow_lower_color1 = Scalar(ldp.h_low, 0, 0);
    cv::Scalar yellow_upper_color1 = Scalar(ldp.h_high, 255, 255);

    inRange(hsvimage, yellow_lower_color1, yellow_upper_color1, yellow_high_mask);

    image.setTo(cv::Scalar(0, 0, 0), yellow_high_mask);
}


void White::image_input(const ifr_interface::msg::BayerImage::SharedPtr msg) {

    cv::Mat raw(msg->height, msg->width, CV_8UC1, reinterpret_cast<void *>(msg->data));
    cv::Mat frame;
    cv::Mat result_image = frame.clone();
    std::vector<Vec4i> lines;
    cv::cvtColor(raw, frame, cv::COLOR_BayerRG2RGB);
    White::Image_processing(frame, lines);
    White::merge(lines, result_image, msg);
    RCLCPP_INFO_STREAM(this->get_logger(), "once");
}


#include "rclcpp_components/register_node_macro.hpp"
RCLCPP_COMPONENTS_REGISTER_NODE(rc24_white_line_detect::White)
