#include "img_saver/img_saver.hpp"
#include <opencv2/imgproc.hpp>
namespace img_saver {
    ImageSaver::ImageSaver(const rclcpp::NodeOptions &opt) : Node("image_saver", opt), count_(0) {
        RCLCPP_INFO_STREAM(this->get_logger(), "Init " << this->get_name());
        dir_ = this->declare_parameter<std::string>("dir", "/tmp");
        period_ = this->declare_parameter("period", 1.0);
        max_ = this->declare_parameter("max", 200);
        // 获取用户的主目录路径
        const char* home_dir = std::getenv("HOME");
        if (!home_dir) {
            RCLCPP_ERROR(this->get_logger(), "Unable to get HOME directory");
            return;
        }
        // 如果路径包含 ~，将其展开为用户的主目录路径
        std::string dir_str = dir_.string();
        if (dir_str[0] == '~') {
            dir_str = std::string(home_dir) + dir_str.substr(1);
            dir_ = std::filesystem::path(dir_str);
        }
        // 创建以当前时间命名的文件夹
        auto now = std::chrono::system_clock::now();
        auto now_c = std::chrono::system_clock::to_time_t(now);
        std::stringstream ss;
        ss << std::put_time(std::localtime(&now_c), "%Y%m%d-%H%M%S");
        //dir_ = std::filesystem::current_path() / ss.str();
        dir_ /= ss.str();
        std::filesystem::create_directories(dir_);


        imgio.init(this, std::bind(&ImageSaver::image_input, this, std::placeholders::_1, std::placeholders::_2));
        last_saved_time_ = this->get_clock()->now();
        RCLCPP_INFO_STREAM(this->get_logger(), "Inited " << this->get_name() << ", save: " << dir_ << ", period: " << period_ << " s, max: " << max_);
    }

    void ImageSaver::image_input(const ImgIO::Img::SharedPtr msg, ImgIO::BackFunc back) {
        if (count_ >= max_) {
            back();
            imgio.reset();
            RCLCPP_INFO_STREAM(this->get_logger(), this->get_name() << " Saved " << count_ << " imgs, stop save");
            return;
        }
        auto now = this->get_clock()->now();
        if ((now - last_saved_time_).seconds() < period_) {
            back();
            return;
        }
        last_saved_time_ = now;
       cv::Mat colorImage;
        // 将灰度图像转换为彩色图像
        cv::cvtColor(ImgIO::getMat(msg), colorImage, cv::COLOR_BayerBG2BGR);
        if (count_ % 5 == 0)
            RCLCPP_INFO_STREAM(this->get_logger(), count_ << ".png saved ");
        std::string filename = dir_ / (std::to_string(count_++) + ".png");
        cv::imwrite(filename, colorImage);
        
    }
}// namespace img_saver

// Register node as a component
#include "rclcpp_components/register_node_macro.hpp"
RCLCPP_COMPONENTS_REGISTER_NODE(img_saver::ImageSaver)