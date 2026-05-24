#ifndef IFR_ROS2_CV__PACKAGE_FAKE_LIDAR__FAKE_LOC_NODE__HPP
#define IFR_ROS2_CV__PACKAGE_FAKE_LIDAR__FAKE_LOC_NODE__HPP
#include "geometry_msgs/msg/transform_stamped.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "rclcpp/rclcpp.hpp"
#include "tf2/LinearMath/Quaternion.h"
#include "tf2_ros/transform_broadcaster.h"
#include <rclcpp/timer.hpp>

namespace fake_lidar {

    class FakeLidarNode : public rclcpp::Node {
    public:
        FakeLidarNode(const rclcpp::NodeOptions &options = rclcpp::NodeOptions());

    private:
        void velocityCallback(const geometry_msgs::msg::Twist::SharedPtr msg);
        void send();

        rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr subscription_;
        std::shared_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;
        rclcpp::TimerBase::SharedPtr timer_;
        double x_, y_, theta_;

        std::string frame_init;
        std::string frame_now;
        std::string cmd_vel;
        long period;
        double factor;

        geometry_msgs::msg::TransformStamped t;
    };

}// namespace fake_lidar
#endif// IFR_ROS2_CV__PACKAGE_FAKE_LIDAR__FAKE_LOC_NODE__HPP
