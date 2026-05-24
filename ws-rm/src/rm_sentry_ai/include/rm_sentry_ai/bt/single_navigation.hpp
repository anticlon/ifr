#include "geometry_msgs/msg/pose_stamped.hpp"
#include "nav2_msgs/action/follow_waypoints.hpp"
#include "nav2_msgs/action/navigate_to_pose.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include <behaviortree_cpp/action_node.h>
#include <behaviortree_cpp/basic_types.h>
#include <behaviortree_cpp/decorator_node.h>
#include <behaviortree_cpp/tree_node.h>
#include <behaviortree_ros2/bt_action_node.hpp>
#include <nav2_msgs/action/detail/navigate_to_pose__struct.hpp>
#include <rclcpp/timer.hpp>
#include <rm_interface/msg/detail/rm_direct_armor__struct.hpp>
#include <rm_interface/msg/detail/rm_target__struct.hpp>
#include <rm_referee_interface/msg/bullet_remaining.hpp>
#include <rm_referee_interface/msg/detail/bullet_remaining__struct.hpp>
#include <rm_referee_interface/msg/detail/game_robot_status__struct.hpp>
#include <rm_referee_interface/msg/detail/game_status__struct.hpp>
#include <rm_referee_interface/msg/game_robot_status.hpp>
#include <rm_referee_interface/msg/game_status.hpp>
#include <std_msgs/msg/bool.hpp>
using FollowWaypoints = nav2_msgs::action::NavigateToPose;
using GoalHandleFollowWaypoints = rclcpp_action::ClientGoalHandle<FollowWaypoints>;

namespace rm_sentry_ai::bt {

    class SingelPoint : public BT::StatefulActionNode {
    public:
        SingelPoint(const std::string &name,
                    const BT::NodeConfig &conf,
                    const BT::RosNodeParams &params);
        BT::NodeStatus onStart() override;
        BT::NodeStatus onRunning() override;
        void onHalted() override;
        static BT::PortsList providedPorts();

        void resultCallback(const rclcpp_action::ClientGoalHandle<FollowWaypoints>::WrappedResult &result);

    private:
        rclcpp::Node::SharedPtr node_;
        geometry_msgs::msg::PoseStamped pose;
        rclcpp_action::Client<FollowWaypoints>::SharedPtr client_;
        GoalHandleFollowWaypoints::SharedPtr goal_handle_;
        std::shared_future<rclcpp_action::ClientGoalHandle<FollowWaypoints>::SharedPtr> future_goal_handle_;
        FollowWaypoints::Goal goal_msg;
        rclcpp_action::Client<FollowWaypoints>::SendGoalOptions send_goal_options;
        bool is_success = false;
    };

}// namespace rm_sentry_ai::bt
