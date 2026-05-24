#ifndef IFR_ROS2_CV__PACKAGE_IMG_SAVER__IMG_SAVER__HPP
#define IFR_ROS2_CV__PACKAGE_IMG_SAVER__IMG_SAVER__HPP
#include <camera_tools/raw_io.hpp>
#include <filesystem>
#include <iomanip>
#include <opencv2/opencv.hpp>
#include <rclcpp/rclcpp.hpp>
#include <string>
namespace img_saver {
    class ImageSaver : public rclcpp::Node {
        using ImgIO = daheng_camera::RawIO;
        ImgIO imgio;
        std::filesystem::path dir_;
        size_t count_;
        rclcpp::Time last_saved_time_;
        double period_;
        size_t max_;

    public:
        ImageSaver(const rclcpp::NodeOptions &opt = rclcpp::NodeOptions());

    private:
        void image_input(const ImgIO::Img::SharedPtr msg, ImgIO::BackFunc back);
    };
}// namespace img_saver
#endif// IFR_ROS2_CV__PACKAGE_IMG_SAVER__IMG_SAVER__HPP
