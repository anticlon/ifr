/// 版权所有: 北方工业大学 IFR 实验室 DreamTeam 战队感知组
/// Copyright: North China University of Technology IFR Laboratory DreamTeam Perception Group
/// 网站(Website): https://github.com/ifr-cv
/// 创建者(Creator): ifr-agx <ifr@ncut.edu.cn>
#ifndef IFR_ROS2_RC24__PACKAGE_RC24_BALL_DETECT__COLOR_DETECT__HPP
#define IFR_ROS2_RC24__PACKAGE_RC24_BALL_DETECT__COLOR_DETECT__HPP
#include <opencv2/core.hpp>
#include <opencv2/opencv.hpp>
#include <random>
#include <rclcpp/rclcpp.hpp>
namespace rc24_ball_detect {


    /// @brief 三色球识别
    /// @details BLUE 100 ~ 140
    /// @details RED1 0 ~ 10
    /// @details RED2 170 ~ 180
    /// @details PURPLE 125 ~ 160
    class ColorDetect {
    public:
        struct Infos {
            int id;
            cv::Rect2f rect;
            enum class Color {
                BLUE,
                RED,
                PURPLE,
                UNKNOWN = -1,
            };
            Color color;
        };

        [[nodiscard]] constexpr static const char *to_string(const Infos::Color &color) {
            switch (color) {
                case Infos::Color::BLUE:
                    return "BLUE";
                case Infos::Color::RED:
                    return "RED";
                case Infos::Color::PURPLE:
                    return "PURPLE";
                case Infos::Color::UNKNOWN:
                    return "UNKNOWN";
                default:
                    return "???";
            }
        }


        /// @brief 识别所有
        static void detect(rclcpp::Node::SharedPtr node, const cv::Mat &mat, std::vector<Infos> &infos);
        /// @brief 识别一个
        static Infos::Color detect(rclcpp::Node::SharedPtr node, const cv::Mat &mat, const cv::Rect &roi);
        /// @brief 识别一个
        static Infos::Color detect(rclcpp::Node::SharedPtr node, const cv::Mat &roi);


        /// 依据颜色随机生成同色系的颜色
        static cv::Vec3b generateRandomColor(const Infos::Color &color, int saturation = 255, int value = 255);
        /// 给定HSV下的H范围, 随机生成颜色, 并返回RGB
        static cv::Vec3b generateRandomColor(int hue_low, int hue_high, int saturation = 255, int value = 255);


    private:
        [[nodiscard]] static double countNonZeroInRange(const cv::Mat &hsv, const cv::Scalar &lower, const cv::Scalar &upper);
    };
}// namespace rc24_ball_detect
#endif// IFR_ROS2_RC24__PACKAGE_RC24_BALL_DETECT__COLOR_DETECT__HPP
