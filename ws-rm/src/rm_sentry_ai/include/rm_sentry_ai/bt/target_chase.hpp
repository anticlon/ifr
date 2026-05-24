#include "rm_interface/msg/rm_direct_armor_trans.hpp"
#include "rm_sentry_ai/bt_cvt.hpp"
#include <behaviortree_cpp/action_node.h>
#include <behaviortree_cpp/basic_types.h>
#include <behaviortree_cpp/decorator_node.h>
#include <behaviortree_cpp/tree_node.h>
#include <behaviortree_ros2/bt_action_node.hpp>
#include <chrono>
#include <geometry_msgs/msg/detail/point_stamped__struct.hpp>
#include <ifr_common/common.h>
#include <nav2_msgs/action/detail/navigate_to_pose__struct.hpp>
#include <rclcpp/logging.hpp>
#include <rclcpp/node.hpp>
#include <rclcpp/publisher.hpp>
#include <rclcpp/subscription.hpp>
#include <rm_interface/msg/detail/rm_direct_armor_trans__struct.hpp>
#include <rm_interface/msg/rm_direct_armor.hpp>
#include <tf2/LinearMath/Matrix3x3.h>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2/LinearMath/Transform.h>
#include <tf2/LinearMath/Vector3.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.h>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
namespace rm_sentry_ai::bt {
    class TargetChase : public BT::StatefulActionNode {
    public:
        TargetChase(const std::string &name,
                    const BT::NodeConfig &conf,
                    const BT::RosNodeParams &params);
        using GoalHandle = rclcpp_action::ClientGoalHandle<nav2_msgs::action::NavigateToPose>;
        BT::NodeStatus onStart() override;
        BT::NodeStatus onRunning() override;
        void onHalted() override;
        // BT::NodeStatus onHalted() override;

        rclcpp::Subscription<rm_interface::msg::RmDirectArmor>::SharedPtr sub_chase_armor;

        // rm_interface::msg::RmDirectArmorTrans msg_trans_debug;
        // rclcpp::Publisher<decltype(msg_trans_debug)>::SharedPtr pub_trans_debug;

        void armorCallback(const rm_interface::msg::RmDirectArmor::SharedPtr data);
        static BT::PortsList providedPorts();


    private:
        rclcpp_action::Client<nav2_msgs::action::NavigateToPose>::SharedPtr client_;
        std::shared_ptr<tf2_ros::Buffer> tf2_buffer_;
        std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
        std::shared_ptr<rclcpp::Node> node_;
        geometry_msgs::msg::PointStamped latest_target_;
        std::atomic_bool has_target_{false};
        std::atomic<bool> goal_done_{false};
        rclcpp_action::ResultCode result_;
    };
}// namespace rm_sentry_ai::bt