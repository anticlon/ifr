#include "ifr_watcher/test_node.hpp"
#include <rclcpp/logging.hpp>
namespace ifr_watcher::test {
    TestNode::TestNode(const rclcpp::NodeOptions &options)
        : rclcpp::Node("test_node", options) {
        RCLCPP_INFO(this->get_logger(), "Starting node");
        // cpu_watcher = ifr_watcher::cpu::makeRegisterClient("ifr_watcher_test", this);
        timer = rclcpp::create_timer(
                this, get_clock(), std::chrono::seconds(1),
                std::bind(&TestNode::timer_handler, this));
        RCLCPP_INFO(this->get_logger(), "Successfully started node");
    }
    void TestNode::timer_handler() {
        for (std::int64_t i = 1; i < 1e8; i++) {
            x = i / x;
            if (!x) x++;
        }
    }
}// namespace ifr_watcher::test

// Register node as a component
#include "rclcpp_components/register_node_macro.hpp"
RCLCPP_COMPONENTS_REGISTER_NODE(ifr_watcher::test::TestNode)