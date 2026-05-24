#include "rm_sentry_ai/bt/single_navigation.hpp"
#include <behaviortree_cpp/action_node.h>
#include <behaviortree_cpp/basic_types.h>
#include <rm_referee_interface/msg/detail/bullet_remaining__struct.hpp>
#include <rm_referee_interface/msg/detail/game_robot_status__struct.hpp>
namespace rm_sentry_ai::bt {
    SingelPoint::SingelPoint(const std::string &name,
                             const BT::NodeConfig &conf,
                             const BT::RosNodeParams &params) : BT::StatefulActionNode(name, conf), node_(params.nh) {
        client_ = rclcpp_action::create_client<FollowWaypoints>(node_, "navigate_to_pose");
        send_goal_options.goal_response_callback = [](auto) {};
        send_goal_options.result_callback = std::bind(
                &SingelPoint::resultCallback, this,
                std::placeholders::_1);
        send_goal_options.feedback_callback =
                [](std::shared_ptr<rclcpp_action::ClientGoalHandle<nav2_msgs::action::NavigateToPose>>,
                   std::shared_ptr<const nav2_msgs::action::NavigateToPose::Feedback>) {
                    // 空实现，或者你想要的逻辑
                };
    }


    void SingelPoint::resultCallback(
            const rclcpp_action::ClientGoalHandle<FollowWaypoints>::WrappedResult &result) {
        if (result.goal_id != future_goal_handle_.get()->get_goal_id()) {
            RCLCPP_DEBUG(
                    node_->get_logger(),
                    "Goal IDs do not match for the current goal handle and received result."
                    "Ignoring likely due to receiving result for an old goal.");
            return;
        }

        if (result.code == rclcpp_action::ResultCode::SUCCEEDED) {
            RCLCPP_WARN_STREAM_THROTTLE(
                    node_->get_logger(), *node_->get_clock(), 1000,
                    "当前导航成功");
            is_success = true;
        }
        if (result.code == rclcpp_action::ResultCode::ABORTED) {
            RCLCPP_ERROR(node_->get_logger(), "导航失败（ABORTED）");
            is_success = false;
        }
    }


    BT::PortsList SingelPoint::providedPorts() {
        return {
                BT::InputPort<geometry_msgs::msg::PoseStamped>("pose"),

        };
    }

    BT::NodeStatus SingelPoint::onStart() {
        if (is_success) return BT::NodeStatus::SUCCESS;
        getInput("pose", pose);
        if (!client_->wait_for_action_server(std::chrono::seconds(1))) {
            RCLCPP_ERROR(node_->get_logger(), " Navigation action server not available.");
            return BT::NodeStatus::FAILURE;
        }
        goal_msg.pose = pose;
        future_goal_handle_ = client_->async_send_goal(goal_msg, send_goal_options);
        /*记录当前导航点*/

        return BT::NodeStatus::RUNNING;
    }
    BT::NodeStatus SingelPoint::onRunning() {

        if (is_success) return BT::NodeStatus::SUCCESS;
        if (future_goal_handle_.valid() && future_goal_handle_.wait_for(std::chrono::seconds(0)) == std::future_status::ready) {
            goal_handle_ = future_goal_handle_.get();
        }

        return BT::NodeStatus::RUNNING;
    }
    void SingelPoint::onHalted() {
        // 实现体可以是空的或取消目标
    }


}// namespace rm_sentry_ai::bt