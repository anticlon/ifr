/// 版权所有: 北方工业大学 IFR 实验室 DreamTeam 战队感知组
/// Copyright: North China University of Technology IFR Laboratory DreamTeam Perception Group
/// 网站(Website): https://github.com/ifr-cv
/// 创建者(Creator): yuanlu <2573580691@qq.com>
#ifndef IFR_ROS2_RC24__PACKAGE_RC24_ZED_VOLLEYBALL__PARAM__HPP
#define IFR_ROS2_RC24__PACKAGE_RC24_ZED_VOLLEYBALL__PARAM__HPP
#include <rcl_interfaces/msg/detail/floating_point_range__struct.hpp>
#include <rcl_interfaces/msg/detail/integer_range__struct.hpp>
#include <rclcpp/node.hpp>
#include <stdexcept>
namespace rc24_zed_volleyball {

    template<class T>
    class Param;

    /// @brief 参数获取器
    template<class T>
    class ParamGetter {
    private:
        ParamGetter(rclcpp::Node *node, std::string name)
            : node(std::move(node)),
              name(std::move(name)) {
        }
        rclcpp::Node *node = nullptr;
        std::string name;
        friend class Param<T>;

    public:
        ParamGetter() {}
        /// @brief 获取参数
        [[nodiscard]] inline T get() {
            if (node == nullptr) throw std::runtime_error("Not Registered ParamGetter");
            T t;
            node->get_parameter(name, t);
            return std::move(t);
        }
    };
    template<class T>
    class Param {
    public:
        Param(rclcpp::Node *node, std::string name, T default_value)
            : node(std::move(node)),
              name(std::move(name)),
              default_value(std::move(default_value)) {
        }
        template<typename U = T, typename std::enable_if_t<std::is_floating_point<U>::value, int> = 0>
        Param &addRange(double fromD, double toD, double stepD = 0) {
            rcl_interfaces::msg::FloatingPointRange range;
            range.set__from_value(fromD).set__to_value(toD).set__step(stepD);
            desc_.floating_point_range.push_back(range);
            return *this;
        }
        template<typename U = T, typename std::enable_if_t<std::is_integral<U>::value, int> = 0>
        Param &addRange(int64_t fromI, int64_t toI, uint64_t stepI = 0) {
            rcl_interfaces::msg::IntegerRange range;
            range.set__from_value(fromI).set__to_value(toI).set__step(stepI);
            desc_.integer_range.push_back(range);
            return *this;
        }
        Param &read_only(bool read_only = false) {
            desc_.read_only = read_only;
            return *this;
        }
        Param &desc(std::string desc = "") {
            desc_.description = desc;
            return *this;
        }

        [[nodiscard]] inline ParamGetter<T> getter() { return ParamGetter<T>(node, name); }

        ~Param() {
            if (!is_declared) declare();
        }

        T declare() {
            if (is_declared) throw std::logic_error("[ROS PARAM]Repeat call declare: " + name + " in " + node->get_name());
            is_declared = true;
            return node->declare_parameter(name, std::move(default_value), desc_);
        }

    private:
        rclcpp::Node *node;
        std::string name;
        T default_value;
        rcl_interfaces::msg::ParameterDescriptor desc_;

        bool is_declared = false;
    };
}// namespace rc24_zed_volleyball
#endif// IFR_ROS2_RC24__PACKAGE_RC24_ZED_VOLLEYBALL__PARAM__HPP
