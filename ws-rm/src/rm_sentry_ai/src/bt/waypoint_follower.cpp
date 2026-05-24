#include "rm_sentry_ai/bt/waypoint_follower.hpp"
#include <behaviortree_cpp/action_node.h>
#include <behaviortree_cpp/basic_types.h>
#include <rm_referee_interface/msg/detail/bullet_remaining__struct.hpp>
#include <rm_referee_interface/msg/detail/game_robot_status__struct.hpp>
namespace rm_sentry_ai::bt {
    WayPointFollow::WayPointFollow(const std::string &name,
                                   const BT::NodeConfig &conf,
                                   const BT::RosNodeParams &params) : BT::StatefulActionNode(name, conf), node_(params.nh) {
        target_sub_ = node_->create_subscription<rm_interface::msg::RmDirectArmor>("/rm/finder/debug/armor", rclcpp::SensorDataQoS(), std::bind(&WayPointFollow::target_callback, this, std::placeholders::_1));
        client_ = rclcpp_action::create_client<FollowWaypoints>(node_, "navigate_to_pose");
        send_goal_options.goal_response_callback = [](auto) {};
        send_goal_options.result_callback = std::bind(
                &WayPointFollow::resultCallback, this,
                std::placeholders::_1);
        send_goal_options.feedback_callback = [this](auto, const std::shared_ptr<const FollowWaypoints::Feedback> feedback) {
            {

                // this->current_index_ = findWaypointIndex(waypoints, feedback->current_pose.pose.position.x, feedback->current_pose.pose.position.y);
                RCLCPP_WARN_STREAM_THROTTLE(
                        node_->get_logger(), *node_->get_clock(), 1000,
                        current_index_);
            }
        };
        timer_send = node_->create_wall_timer(std::chrono::seconds(20), std::bind(&WayPointFollow::timeCallback, this));
        in_game_receive = node_->create_subscription<rm_referee_interface::msg::GameStatus>("/serial/referee/GameStatus", rclcpp::SensorDataQoS(), std::bind(&WayPointFollow::updateIsGame, this, std::placeholders::_1));
        robot_status_recevie = node_->create_subscription<rm_referee_interface::msg::GameRobotStatus>("/serial/referee/GameRobotStatus", rclcpp::SensorDataQoS(), std::bind(&WayPointFollow::updateRobotStatus, this, std::placeholders::_1));
        bullet_remaining_receive = node_->create_subscription<rm_referee_interface::msg::BulletRemaining>("/serial/referee/BulletRemaining", rclcpp::SensorDataQoS(), std::bind(&WayPointFollow::updateBulletRemaining, this, std::placeholders::_1));
        rclcpp::QoS qos_pub(1);
        qos_pub.reliable();
        pub_shut_scan = node_->create_publisher<decltype(msg_no_shut_scan)>("/lidar/dyn_scan", qos_pub);
    }
    void WayPointFollow::timeCallback() {

        if (!healthy || less_bullet) {
            current_index_ = 0;
            return;
        }
        onStart();
    }

    void WayPointFollow::resultCallback(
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
            if (!healthy || less_bullet) {
                current_index_ = 0;
                return;
            }
            std::this_thread::sleep_for(std::chrono::seconds(10));
            current_index_++;
            onStart();
        }
        if (result.code == rclcpp_action::ResultCode::ABORTED) {
            RCLCPP_ERROR(node_->get_logger(), "导航失败（ABORTED）");
            if (!healthy || less_bullet) {
                current_index_ = 0;
                return;
            }
            current_index_++;
            onStart();
        }
    }

    void WayPointFollow::updateBulletRemaining(const rm_referee_interface::msg::BulletRemaining::SharedPtr data) {
        if (data->bullet_remaining_num_17mm == 0) less_bullet = true;
        else
            less_bullet = false;
    }
    void WayPointFollow::updateRobotStatus(const rm_referee_interface::msg::GameRobotStatus::SharedPtr data) {
        if (data->remain_hp <= 200) {
            RCLCPP_WARN_STREAM_THROTTLE(
                    node_->get_logger(), *node_->get_clock(), 1000,
                    "血量过低");
            healthy = false;
        }

        else {

            healthy = true;
        }
    }

    void WayPointFollow::updateIsGame(const rm_referee_interface::msg::GameStatus::SharedPtr data) {
        if (data->game_progress == 4) in_game = true;

        else
            in_game = false;
        // RCLCPP_INFO_STREAM(this->get_logger(), "value" << in_game << " " << data->game_progress << ", " << data->stage_remain_time);
    }
    BT::PortsList WayPointFollow::providedPorts() {
        return {
                BT::InputPort<geometry_msgs::msg::PoseStamped>("pose1"),
                BT::InputPort<geometry_msgs::msg::PoseStamped>("pose2"),
                BT::InputPort<geometry_msgs::msg::PoseStamped>("pose3"),
                BT::InputPort<geometry_msgs::msg::PoseStamped>("pose4"),

        };
    }

    void WayPointFollow::target_callback(const rm_interface::msg::RmDirectArmor::SharedPtr data) {
        if (data->is_valid) has_target = true;
        else
            has_target = false;
    }


    void WayPointFollow::getpose() {
        waypoints.clear();
        geometry_msgs::msg::PoseStamped pose;
        getInput("pose1", pose);
        waypoints.push_back(pose);
        getInput("pose2", pose);
        waypoints.push_back(pose);
        getInput("pose3", pose);
        waypoints.push_back(pose);
        getInput("pose4", pose);
        waypoints.push_back(pose);
    }
    BT::NodeStatus WayPointFollow::onStart() {

        if (!in_game) return BT::NodeStatus::FAILURE;
        if (!healthy || less_bullet) {
            current_index_ = 0;
            return BT::NodeStatus::SUCCESS;
        }

        getpose();
        // if (goal_handle_ && goal_handle_->get_status() == rclcpp_action::GoalStatus::STATUS_EXECUTING) {
        //     RCLCPP_WARN(node_->get_logger(), "已有目标正在执行，跳过新目标");
        //     return BT::NodeStatus::RUNNING;
        // }
        if (current_index_ >= waypoints.size()) {
            return BT::NodeStatus::RUNNING;
        }
        if (!client_->wait_for_action_server(std::chrono::seconds(1))) {
            RCLCPP_ERROR(node_->get_logger(), " Navigation action server not available.");
            return BT::NodeStatus::FAILURE;
        }

        goal_msg.pose = waypoints[current_index_];
        future_goal_handle_ = client_->async_send_goal(goal_msg, send_goal_options);
        /*记录当前导航点*/

        navigation_paused_ = false;
        return BT::NodeStatus::RUNNING;
    }
    BT::NodeStatus WayPointFollow::onRunning() {
        if (!healthy || less_bullet) {
            current_index_ = 0;
            return BT::NodeStatus::SUCCESS;
        }
        if (current_index_ == 0) {


            msg_no_shut_scan.data = false;
            pub_shut_scan->publish(msg_no_shut_scan);
        }
        if (current_index_ >= waypoints.size()) {
            RCLCPP_INFO(node_->get_logger(), "所有导航已完成");
            current_index_ = 0;
            return BT::NodeStatus::SUCCESS;
        }
        if (future_goal_handle_.valid() && future_goal_handle_.wait_for(std::chrono::seconds(0)) == std::future_status::ready) {
            goal_handle_ = future_goal_handle_.get();
        }

        return BT::NodeStatus::RUNNING;
    }
    void WayPointFollow::onHalted() {
        // 实现体可以是空的或取消目标
    }


}// namespace rm_sentry_ai::bt