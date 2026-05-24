#include "fake_lidar/fake_loc_node.hpp"
#include <chrono>
#include <rclcpp/logging.hpp>
namespace fake_lidar {

    FakeLidarNode::FakeLidarNode(const rclcpp::NodeOptions &options)
        : rclcpp::Node("fake_lidar", options),
          x_(0.0), y_(0.0), theta_(0.0) {


        frame_init = this->declare_parameter<std::string>("frame_init", "lidar_init");
        frame_now = this->declare_parameter<std::string>("frame_now", "lidar_now");
        cmd_vel = this->declare_parameter<std::string>("cmd_vel", "/cmd_vel");
        period = this->declare_parameter<long>("period", 10);
        factor = this->declare_parameter<double>("factor", 0.01);


        subscription_ = this->create_subscription<geometry_msgs::msg::Twist>(cmd_vel, 10, std::bind(&FakeLidarNode::velocityCallback, this, std::placeholders::_1));
        tf_broadcaster_ = std::make_shared<tf2_ros::TransformBroadcaster>(*this);
        if (period >= 0) timer_ = this->create_wall_timer(std::chrono::milliseconds(period), std::bind(&FakeLidarNode::send, this));

        RCLCPP_INFO_STREAM(this->get_logger(), "Started FakeLidarNode: [" << frame_init << "] -> [" << frame_now << "], in = \"" << cmd_vel << "\", period = " << period << "ms, factor = " << factor << ".");


        t.header.stamp = this->get_clock()->now();
        t.header.frame_id = frame_init;
        t.child_frame_id = frame_now;
        t.transform.translation.x = x_;
        t.transform.translation.y = y_;
        t.transform.translation.z = 0.0;
        tf2::Quaternion q;
        q.setRPY(0, 0, theta_);
        t.transform.rotation.x = q.x();
        t.transform.rotation.y = q.y();
        t.transform.rotation.z = q.z();
        t.transform.rotation.w = q.w();

        if (period < 0) send();
    }


    void FakeLidarNode::velocityCallback(const geometry_msgs::msg::Twist::SharedPtr msg) {
        double vx = msg->linear.x;
        double vy = msg->linear.y;
        double vtheta = msg->angular.z;

        x_ += (vx * cos(theta_) - vy * sin(theta_)) * factor;
        y_ += (vx * sin(theta_) + vy * cos(theta_)) * factor;
        theta_ += vtheta * factor;


        t.header.stamp = this->get_clock()->now();
        t.header.frame_id = frame_init;
        t.child_frame_id = frame_now;
        t.transform.translation.x = x_;
        t.transform.translation.y = y_;
        t.transform.translation.z = 0.0;
        tf2::Quaternion q;
        q.setRPY(0, 0, theta_);
        t.transform.rotation.x = q.x();
        t.transform.rotation.y = q.y();
        t.transform.rotation.z = q.z();
        t.transform.rotation.w = q.w();
    }

    void FakeLidarNode::send() {
        t.header.stamp = this->get_clock()->now();
        tf_broadcaster_->sendTransform(t);
    }

}// namespace fake_lidar

#include "rclcpp_components/register_node_macro.hpp"

// Register the component with class_loader.
// This acts as a sort of entry point, allowing the component to be discoverable when its library
// is being loaded into a running process.
RCLCPP_COMPONENTS_REGISTER_NODE(fake_lidar::FakeLidarNode)