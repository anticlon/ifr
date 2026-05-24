#ifndef IFR_ROS2_CV__PACKAGE_IFR_WATCHER__TEST_NODE__HPP
#define IFR_ROS2_CV__PACKAGE_IFR_WATCHER__TEST_NODE__HPP
#include "cpu_watcher.hpp"
#include <rclcpp/node.hpp>
namespace ifr_watcher::test {
    class TestNode : public rclcpp::Node {
        ifr_watcher::cpu::RegisterClient cpu_watcher{"node", this};
        rclcpp::TimerBase::SharedPtr timer;
        void timer_handler();

    public:
        double x = 1;
        TestNode(const rclcpp::NodeOptions &options);
    };
}// namespace ifr_watcher::test
#endif// IFR_ROS2_CV__PACKAGE_IFR_WATCHER__TEST_NODE__HPP
