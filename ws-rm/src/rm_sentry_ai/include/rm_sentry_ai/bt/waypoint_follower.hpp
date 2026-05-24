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

    class WayPointFollow : public BT::StatefulActionNode {
    public:
        WayPointFollow(const std::string &name,
                       const BT::NodeConfig &conf,
                       const BT::RosNodeParams &params);
        BT::NodeStatus onStart() override;
        BT::NodeStatus onRunning() override;
        void onHalted() override;
        static BT::PortsList providedPorts();
        void target_callback(const rm_interface::msg::RmDirectArmor::SharedPtr data);
        void getpose();
        void resultCallback(const rclcpp_action::ClientGoalHandle<FollowWaypoints>::WrappedResult &result);
        void updateIsGame(const rm_referee_interface::msg::GameStatus::SharedPtr data);
        void updateRobotStatus(const rm_referee_interface::msg::GameRobotStatus::SharedPtr data);
        void updateBulletRemaining(const rm_referee_interface::msg::BulletRemaining::SharedPtr data);
        void timeCallback();

    private:
        rclcpp ::Subscription<rm_referee_interface::msg::GameStatus>::SharedPtr in_game_receive;
        rclcpp ::Subscription<rm_referee_interface::msg::GameRobotStatus>::SharedPtr robot_status_recevie;
        rclcpp ::Subscription<rm_referee_interface::msg::BulletRemaining>::SharedPtr bullet_remaining_receive;
        std_msgs::msg::Bool msg_no_shut_scan;
        rclcpp::Publisher<decltype(msg_no_shut_scan)>::SharedPtr pub_shut_scan;

        rclcpp::Node::SharedPtr node_;
        rclcpp_action::Client<FollowWaypoints>::SharedPtr client_;
        GoalHandleFollowWaypoints::SharedPtr goal_handle_;
        rclcpp::Subscription<rm_interface::msg::RmDirectArmor>::SharedPtr target_sub_;
        std::vector<geometry_msgs::msg::PoseStamped> waypoints;
        std::shared_future<rclcpp_action::ClientGoalHandle<FollowWaypoints>::SharedPtr> future_goal_handle_;
        FollowWaypoints::Goal goal_msg;
        rclcpp_action::Client<FollowWaypoints>::SendGoalOptions send_goal_options;
        bool has_target = false;
        bool navigation_paused_ = false;
        size_t current_index_ = 0;
        size_t last_handel_index = 0;
        std::vector<geometry_msgs::msg::PoseStamped> remaining_waypoints;
        rclcpp::TimerBase::SharedPtr timer_send;
        bool in_game = false;
        bool less_bullet = false;
        bool healthy = true;
    };

}// namespace rm_sentry_ai::bt
