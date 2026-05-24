#ifndef IFR_ROS2_CV__PACKAGE_IFR_COMMON__OUTPUTS__HPP
#define IFR_ROS2_CV__PACKAGE_IFR_COMMON__OUTPUTS__HPP
#include <builtin_interfaces/msg/detail/duration__struct.hpp>
#include <builtin_interfaces/msg/detail/time__struct.hpp>
#include <geometry_msgs/msg/detail/pose_stamped__struct.hpp>
#include <iomanip>
#include <ostream>

template<class _Traits>
inline std::basic_ostream<char, _Traits> &
operator<<(std::basic_ostream<char, _Traits> &__out, const geometry_msgs::msg::PoseStamped &pose_s) {
    __out << '[';
    __out << pose_s.header.frame_id << ", " << pose_s.header.stamp.sec << "." << pose_s.header.stamp.nanosec << "; ";
    const auto &p = pose_s.pose.position;
    __out << p.x << ", " << p.y << ", " << p.z << "; ";
    const auto &o = pose_s.pose.orientation;
    __out << o.x << ", " << o.y << ", " << o.z << ", " << o.w;
    __out << ']';
    return __out;
}

template<class _Traits>
inline std::basic_ostream<char, _Traits> &
operator<<(std::basic_ostream<char, _Traits> &__out, const builtin_interfaces::msg::Duration &d) {
    // "秒.纳秒"
    __out << d.sec << "." << std::setw(9) << std::setfill('0') << d.nanosec;
    return __out;
}

template<class _Traits>
inline std::basic_ostream<char, _Traits> &
operator<<(std::basic_ostream<char, _Traits> &__out, const builtin_interfaces::msg::Time &t) {
    // "秒.纳秒"
    __out << t.sec << "." << std::setw(9) << std::setfill('0') << t.nanosec;
    return __out;
}

template<class _Traits, class _T>
inline std::basic_ostream<char, _Traits> &
operator<<(std::basic_ostream<char, _Traits> &__out, const builtin_interfaces::msg::Time_<_T> &t) {
    // "秒.纳秒"
    __out << t.sec << "." << std::setw(9) << std::setfill('0') << t.nanosec;
    return __out;
}
#endif// IFR_ROS2_CV__PACKAGE_IFR_COMMON__OUTPUTS__HPP
