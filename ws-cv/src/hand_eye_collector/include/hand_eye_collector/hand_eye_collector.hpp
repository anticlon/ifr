#pragma once

#include <cmath>
#include <ifr_interface/msg/bayer_image.hpp>
#include <message_filters/subscriber.h>
#include <message_filters/sync_policies/approximate_time.h>
#include <message_filters/synchronizer.h>
#include <opencv2/opencv.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rm_interface/msg/serial_imu_data.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <tf2/LinearMath/Quaternion.h>// 必须包含这个头文件

namespace hand_eye_collector {

    class HandEyeCollector : public rclcpp::Node {
    public:
        explicit HandEyeCollector(const rclcpp::NodeOptions &options = rclcpp::NodeOptions());

    private:
        using SyncPolicy = message_filters::sync_policies::ApproximateTime<ifr_interface::msg::BayerImage, rm_interface::msg::SerialImuData>;
        using Synchronizer = message_filters::Synchronizer<SyncPolicy>;

        void callback(
                const ifr_interface::msg::BayerImage::ConstSharedPtr &img,
                const rm_interface::msg::SerialImuData::ConstSharedPtr &imu);

        cv::Mat convertBayerToBGR(const ifr_interface::msg::BayerImage::ConstSharedPtr &img);

        message_filters::Subscriber<ifr_interface::msg::BayerImage> img_sub_;
        message_filters::Subscriber<rm_interface::msg::SerialImuData> imu_sub_;
        std::shared_ptr<Synchronizer> sync_;

        int index_;
        std::string img_dir_;
        std::string txt_dir_;
        rclcpp::Time last_save_time_;
    };

}// namespace hand_eye_collector
