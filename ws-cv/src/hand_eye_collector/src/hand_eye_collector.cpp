#include "hand_eye_collector/hand_eye_collector.hpp"
#include <ament_index_cpp/get_package_share_directory.hpp>
#include <filesystem>
#include <fstream>
#include <rclcpp/logging.hpp>
namespace hand_eye_collector {
#define time_jiange 1
    HandEyeCollector::HandEyeCollector(const rclcpp::NodeOptions &options)
        : Node("hand_eye_collector"),
          index_(1),
          last_save_time_(0, 0, RCL_ROS_TIME) {
        std::string package_path = "/home/ifr/ifr-ros2/ws-cv/src/hand_eye_collector";

        img_dir_ = package_path + "/img/";
        txt_dir_ = package_path + "/txt/";

        try {
            if (!std::filesystem::exists(img_dir_)) {
                std::filesystem::create_directories(img_dir_);
                RCLCPP_INFO(this->get_logger(), "目录不存在，已创建: %s", img_dir_.c_str());
            }
            if (!std::filesystem::exists(txt_dir_)) {
                std::filesystem::create_directories(txt_dir_);
                RCLCPP_INFO(this->get_logger(), "目录不存在，已创建: %s", txt_dir_.c_str());
            }
        } catch (const std::filesystem::filesystem_error &e) {
            RCLCPP_ERROR(this->get_logger(), "创建目录失败: %s", e.what());
        }

        rmw_qos_profile_t qos_best_effort = rmw_qos_profile_sensor_data;
        rmw_qos_profile_t qos_reliable = rmw_qos_profile_default;
        img_sub_.subscribe(this, "/image_bayer/image", qos_reliable);
        imu_sub_.subscribe(this, "/serial/revice", qos_best_effort);

        sync_ = std::make_shared<Synchronizer>(
                SyncPolicy(200), img_sub_, imu_sub_);
        sync_->registerCallback(
                std::bind(&HandEyeCollector::callback, this,
                          std::placeholders::_1, std::placeholders::_2));
    }

    void HandEyeCollector::callback(
            const ifr_interface::msg::BayerImage::ConstSharedPtr &img,
            const rm_interface::msg::SerialImuData::ConstSharedPtr &imu) {
        rclcpp::Time current_time(img->header.stamp);

        if ((current_time - last_save_time_).seconds() < time_jiange) {
            return;
        }
        last_save_time_ = current_time;

        // 1. 图像处理与保存
        cv::Mat image = convertBayerToBGR(img);


        std::string img_path = img_dir_ + std::to_string(index_) + ".jpg";
        cv::imwrite(img_path, image);

        // 2. 欧拉角转四元数
        double d2r = M_PI / 180.0;

        tf2::Quaternion q;
        /**
   * tf2::setRPY 的参数顺序是 (Roll, Pitch, Yaw)，分别对应绕 (X, Y, Z) 轴旋转
   * 根据你的定义：
   * Pitch 绕 X 轴 -> 对应 setRPY 第一个参数
   * Roll  绕 Y 轴 -> 对应 setRPY 第二个参数
   * Yaw   绕 Z 轴 -> 对应 setRPY 第三个参数
   */
        q.setRPY(imu->roll * d2r, imu->pitch * d2r, imu->yaw * d2r);

        // 3. 保存四元数到文件
        std::string txt_path = txt_dir_ + std::to_string(index_) + ".txt";
        std::ofstream ofs(txt_path);
        if (ofs.is_open()) {
            // tf2::Quaternion 的访问器是方法：w(), x(), y(), z()
            // 存储顺序通常为 w x y z 或 x y z w，这里按你原来的 w x y z
            ofs << q.w() << " " << q.x() << " " << q.y() << " " << q.z();
            ofs.close();
        }
        RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 1e3, "Saved pair %d | Yaw: %.2f Pitch: %.2f Roll: %.2f",
                             index_, imu->yaw, imu->pitch, imu->roll);
        index_++;
    }

    cv::Mat HandEyeCollector::convertBayerToBGR(
            const ifr_interface::msg::BayerImage::ConstSharedPtr &img) {
        cv::Mat bayer(img->height, img->width, CV_8UC1,
                      reinterpret_cast<void *>(img->data));

        cv::Mat bgr;
        cv::cvtColor(bayer, bgr, cv::COLOR_BayerRG2BGR);
        return bgr;
    }

}// namespace hand_eye_collector
#include "rclcpp_components/register_node_macro.hpp"
RCLCPP_COMPONENTS_REGISTER_NODE(hand_eye_collector::HandEyeCollector)
