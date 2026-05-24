#include "rm_sentry_ai/robot_to_odom.hpp"
namespace rm_sentry_ai {
    RobotCenterTransformer::RobotCenterTransformer(const rclcpp::NodeOptions &options) : rclcpp::Node("robot_center_transformer", options) {

        tf_broadcaster_ = std::make_shared<tf2_ros::StaticTransformBroadcaster>(this);
        timer_ = this->create_wall_timer(
                std::chrono::milliseconds(50),// 20Hz
                std::bind(&RobotCenterTransformer::publishTransform, this));
    }
    void RobotCenterTransformer::publishTransform() {
        geometry_msgs::msg::Pose robot_center_pose;
        robot_center_pose.position.x = 0.0;
        robot_center_pose.position.y = 0.0;
        robot_center_pose.position.z = 0.0;
        robot_center_pose.orientation.w = 1.0;
        geometry_msgs::msg::TransformStamped transform;
        transform.header.stamp = this->now();
        transform.header.frame_id = "robot_center";// 父坐标系
        transform.child_frame_id = "odom";         // 子坐标系
        transform.transform.translation.x = robot_center_pose.position.x;
        transform.transform.translation.y = robot_center_pose.position.y;
        transform.transform.translation.z = robot_center_pose.position.z;
        transform.transform.rotation = robot_center_pose.orientation;
        //if (tf_broadcaster_->canTransform("map", "robot_center", this->get_clock(), rclcpp::Duration(10)))
        tf_broadcaster_->sendTransform(transform);
    }
}// namespace rm_sentry_ai
#include "rclcpp_components/register_node_macro.hpp"
RCLCPP_COMPONENTS_REGISTER_NODE(rm_sentry_ai::RobotCenterTransformer)