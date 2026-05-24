/// 版权所有: 北方工业大学 IFR 实验室 DreamTeam 战队感知组
/// Copyright: North China University of Technology IFR Laboratory DreamTeam Perception Group
/// 网站(Website): https://github.com/ifr-cv
/// 创建者(Creator): ifr-agx <ifr@ncut.edu.cn>
#include "rc24_ball_detect/color_detect.hpp"
#include <opencv2/imgproc.hpp>
#include <string>
namespace rc24_ball_detect {

    void ColorDetect::detect(rclcpp::Node::SharedPtr node, const cv::Mat &mat, std::vector<Infos> &infos) {
        for (auto &info: infos) {
            cv::Mat roi = mat(info.rect);
            info.color = detect(node, roi);
        }
    }
    ColorDetect::Infos::Color ColorDetect::detect(rclcpp::Node::SharedPtr node, const cv::Mat &mat, const cv::Rect &roi) {
        return detect(node, mat(roi));
    }
    ColorDetect::Infos::Color ColorDetect::detect(rclcpp::Node::SharedPtr node, const cv::Mat &roi) {
        auto inference_logger = node->get_logger();
        // Convert ROI to HSV color space
        cv::Mat hsv;
        cv::cvtColor(roi, hsv, cv::COLOR_BGR2HSV);

        // Separate the H channel
        cv::Mat hsv_channels[3];
        cv::split(hsv, hsv_channels);
        cv::Mat h_channel = hsv_channels[0];

        // Calculate histogram for the H channel    
        int histSize = 180;// Hue values range from 0 to 179
        float range[] = {0, 180};
        const float *histRange = {range};
        cv::Mat hist;
        cv::calcHist(&h_channel, 1, 0, cv::Mat(), hist, 1, &histSize, &histRange, true, false);

        // Find the most frequent hue value
        double maxVal = 0; 
        int maxIdx = 0;
        cv::minMaxIdx(hist, nullptr, &maxVal, nullptr, &maxIdx);
        
        // Hue center values for Blue, Red, and Purple
        int hue_blue = 120;  // Around 120 for blue
        int hue_red = 0;     // Around 0 or 180 for red
        int hue_purple = 150;// Around 140 for purple

        // Calculate the closest color
        int distance_blue = std::abs(maxIdx - hue_blue);
        int distance_red = std::min(std::abs(maxIdx - hue_red), std::abs(maxIdx - 180 + hue_red));
        int distance_purple = std::abs(maxIdx - hue_purple);
        RCLCPP_INFO_STREAM(inference_logger, "maxIdx="<<maxIdx<<" distance_blue="<<distance_blue<<" distance_red="<<distance_red<<" distance_purple="<<distance_purple);
#if 0
        //直方图错误
        static int i;
        static constexpr const char *dir = "/home/ifr/ifr-ros2/ws-rc24/src/assets/tmp/";
        auto x = roi.clone();
        cv::putText(x,
                    std::to_string(distance_blue) + "," +
                            std::to_string(distance_red) + "," +
                            std::to_string(distance_purple),
                    roi.size() / 2, cv::FONT_HERSHEY_SIMPLEX, 0.7, cv::Scalar{0, 0, 0});
        cv::imwrite(dir + std::to_string(++i) + ".png", x);
#endif


        if (distance_blue < distance_red && distance_blue < distance_purple) {
            return Infos::Color::BLUE;
        } else if (distance_red < distance_blue && distance_red < distance_purple) {
            return Infos::Color::RED;
        } else {
            return Infos::Color::PURPLE;
        }
    }
    

    // ColorDetect::Infos::Color ColorDetect::detect(const cv::Mat &roi) {
    //     // Convert ROI to HSV color space
    //     cv::Mat hsv;
    //     cv::cvtColor(roi, hsv, cv::COLOR_BGR2HSV);

    //     // Define color ranges for blue, red, purple
    //     cv::Scalar blue_lower(100, 150, 150), blue_upper(140, 255, 255);
    //     cv::Scalar red_lower1(0, 120, 70), red_upper1(10, 255, 255);
    //     cv::Scalar red_lower2(170, 120, 70), red_upper2(180, 255, 255);
    //     cv::Scalar purple_lower(125, 50, 50), purple_upper(160, 255, 255);

    //     // Calculate non-zero counts for each color
    //     double blue_count = countNonZeroInRange(hsv, blue_lower, blue_upper);
    //     double red_count = countNonZeroInRange(hsv, red_lower1, red_upper1) + countNonZeroInRange(hsv, red_lower2, red_upper2);
    //     double purple_count = countNonZeroInRange(hsv, purple_lower, purple_upper);

    //     if (blue_count <= 0 && red_count <= 0 && purple_count <= 0) return Infos::Color::UNKNOWN;

    //     // Determine which color has the highest count
    //     if (blue_count > red_count && blue_count > purple_count) {
    //         return Infos::Color::BLUE;
    //     } else if (red_count > blue_count && red_count > purple_count) {
    //         return Infos::Color::RED;
    //     } else {
    //         return Infos::Color::PURPLE;
    //     }
    // }
    double ColorDetect::countNonZeroInRange(const cv::Mat &hsv, const cv::Scalar &lower, const cv::Scalar &upper) {
        cv::Mat mask;
        cv::inRange(hsv, lower, upper, mask);
        return cv::countNonZero(mask);
    }
    cv::Vec3b ColorDetect::generateRandomColor(const Infos::Color &color, int saturation, int value) {
        switch (color) {
            case Infos::Color::BLUE:
                return generateRandomColor(100, 130, saturation, value);
            case Infos::Color::RED:
                return generateRandomColor(-10, 10, saturation, value);
            case Infos::Color::PURPLE:
                return generateRandomColor(125, 160, saturation, value);
            default:
                return generateRandomColor(0, 179, saturation, value);
        }
    }
    cv::Vec3b ColorDetect::generateRandomColor(int hue_low, int hue_high, int saturation, int value) {
        std::random_device rd;
        std::mt19937 gen(rd());
        std::uniform_int_distribution<> hue_dist(hue_low, hue_high);
        std::uniform_int_distribution<> sat_dist(100, saturation);
        std::uniform_int_distribution<> val_dist(100, value);

        int hue = hue_dist(gen);
        int sat = sat_dist(gen);
        int val = val_dist(gen);
        if (hue < 0) hue += 180;// 0~179

        cv::Mat hsv(1, 1, CV_8UC3, cv::Scalar(hue, sat, val));
        cv::Mat rgb;
        cv::cvtColor(hsv, rgb, cv::COLOR_HSV2BGR);

        return rgb.at<cv::Vec3b>(0, 0);
    }
}// namespace rc24_ball_detect