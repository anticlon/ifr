#include "rm_sentry_ai/bt/target_chase.hpp"
#include "ifr_common/outputs.hpp"
#include "rm_sentry_ai/bt_cvt.hpp"
#include "rm_sentry_ai/bt_defs.hpp"
#include <behaviortree_cpp/action_node.h>
#include <rclcpp/logging.hpp>
#include <rclcpp/qos.hpp>
#include <rclcpp/subscription.hpp>
#include <rclcpp_action/client.hpp>
#include <rm_interface/msg/detail/rm_direct_armor__struct.hpp>

namespace rm_sentry_ai::bt {
    TargetChase::TargetChase(const std::string &name,
                             const BT::NodeConfig &conf,
                             const BT::RosNodeParams &params)
        : BT::StatefulActionNode(name, conf), node_(params.nh) {
        sub_chase_armor = node_->create_subscription<rm_interface::msg::RmDirectArmor>(
                "/rm/finder/debug/armor", rclcpp::SensorDataQoS(), std::bind(&TargetChase::armorCallback, this, std::placeholders::_1));

        //   pub_trans_debug = node_->create_publisher<decltype(msg_trans_debug)>("/trans/debug/send", rclcpp::SensorDataQoS());
        tf2_buffer_ = std::make_shared<tf2_ros::Buffer>(node_->get_clock());
        tf2_buffer_->setUsingDedicatedThread(true);
        tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf2_buffer_, node_, false);
        client_ = rclcpp_action::create_client<nav2_msgs::action::NavigateToPose>(node_, "navigate_to_pose");
    }


    void TargetChase::armorCallback(const rm_interface::msg::RmDirectArmor::SharedPtr data) {
        geometry_msgs::msg::PointStamped src;
        try {
            src.header = data->header;
            src.point = data->pose.position;
            geometry_msgs::msg::PointStamped dst;
            rclcpp::Time stamp = data->header.stamp;
            if (tf2_buffer_->canTransform("map", src.header.frame_id, stamp, rclcpp::Duration(10))) {
                auto t = tf2_buffer_->lookupTransform("map", src.header.frame_id, stamp);
                tf2::doTransform(src, dst, t);
                // msg_trans_debug.pose = dst;
                latest_target_ = dst;
                has_target_ = true;
                // pub_trans_debug->publish(msg_trans_debug);
                RCLCPP_INFO_STREAM(node_->get_logger(), "开始追击");
            }
        } catch (std::exception &ex) {
            RCLCPP_ERROR_STREAM_THROTTLE(
                    node_->get_logger(), *node_->get_clock(),
                    100,
                    "Can toMap1: " << ex.what());
        }
    }
    BT::PortsList TargetChase::providedPorts() {
        return {};// 若你需要端口，例如目标坐标，可在此添加
    }
    BT::NodeStatus TargetChase::onStart() {
        if (!has_target_) {
            RCLCPP_WARN(node_->get_logger(), "[TargetChase] No target available.");
            return BT::NodeStatus::FAILURE;
        }

        if (!client_->wait_for_action_server(std::chrono::seconds(1))) {
            RCLCPP_ERROR(node_->get_logger(), "[TargetChase] Navigation action server not available.");
            return BT::NodeStatus::FAILURE;
        }

        nav2_msgs::action::NavigateToPose::Goal goal;
        goal.pose.header.stamp = node_->now();
        goal.pose.header.frame_id = "map";
        goal.pose.pose.position = latest_target_.point;
        goal.pose.pose.orientation.w = 1.0;
        goal.pose.pose.position.z = 0.0;

        goal_done_ = false;

        auto send_goal_options = rclcpp_action::Client<nav2_msgs::action::NavigateToPose>::SendGoalOptions();
        send_goal_options.result_callback = [this](const GoalHandle::WrappedResult &result) {
            result_ = result.code;
            goal_done_ = true;
        };

        client_->async_send_goal(goal, send_goal_options);

        RCLCPP_INFO_STREAM(node_->get_logger(), "[TargetChase] Sent goal to: "
                                                        << goal.pose.pose.position.x << ", " << goal.pose.pose.position.y);
        return BT::NodeStatus::RUNNING;
    }
    BT::NodeStatus TargetChase::onRunning() {
        if (!goal_done_) {
            return BT::NodeStatus::RUNNING;
        }

        if (result_ == rclcpp_action::ResultCode::SUCCEEDED) {
            RCLCPP_INFO(node_->get_logger(), "[TargetChase] Goal succeeded.");
            return BT::NodeStatus::SUCCESS;
        } else {
            RCLCPP_WARN(node_->get_logger(), "[TargetChase] Goal failed or aborted.");
            return BT::NodeStatus::FAILURE;
        }
    }
    void TargetChase::onHalted() {
        // 实现体可以是空的或取消目标
    }


}// namespace rm_sentry_ai::bt