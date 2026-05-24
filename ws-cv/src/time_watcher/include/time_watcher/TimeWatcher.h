#ifndef IFR_ROS2_CV__PACKAGE_TIME_WATCHER__TIMEWATCHER__H
#define IFR_ROS2_CV__PACKAGE_TIME_WATCHER__TIMEWATCHER__H
#include <cstdint>
#include <ifr_interface/msg/detail/time_watcher__struct.hpp>
#include <rclcpp/node.hpp>
#include <rclcpp/publisher.hpp>

#define IFR_USE_TIME_WATCHER true
namespace time_watcher {
    class TimeWatcher {
        ifr_interface::msg::TimeWatcher msg_time;///< 时间数据
        rclcpp::Publisher<decltype(msg_time)>::SharedPtr pub_time;
        const rclcpp::Node *const node;

    public:
        TimeWatcher(rclcpp::Node *node) : node(node) {
            pub_time = node->create_publisher<decltype(msg_time)>("/ifr/time_watcher", 10);
        }
        bool record(const std::int64_t id) noexcept {
            if (pub_time->get_subscription_count() > 0) {
                msg_time.time = node->now();
                msg_time.id = id;
                pub_time->publish(msg_time);
                return true;
            }
            return false;
        }
    };
}// namespace time_watcher

#define IFR_TW_DECLARE time_watcher::TimeWatcher __ifr_time_watcher__
#define IFR_TW_INIT(name) __ifr_time_watcher__(this)

#if IFR_USE_TIME_WATCHER
#define IFR_TW_RECORD(id) ((__ifr_time_watcher__)->record(id))
#else
#define IFR_TW_RECORD(id) (false)
#endif

#endif// IFR_ROS2_CV__PACKAGE_TIME_WATCHER__TIMEWATCHER__H
