#ifndef IFR_ROS2_CV__PACKAGE_IFR_COMMON__DEFS__H
#define IFR_ROS2_CV__PACKAGE_IFR_COMMON__DEFS__H

#include <cstdint>
#include <ifr_interface/msg/detail/team__struct.hpp>
#include <set>
#include <sys/types.h>
#include <type_traits>

namespace ifr_interface::defs {
#define IFR_INTERFACE_ENUM_CAST(Enum, type, field)                             \
    inline Enum to##Enum(const type &t) { return static_cast<Enum>(t.field); } \
    inline Enum to##Enum(const type::SharedPtr &t) {                           \
        return static_cast<Enum>(t->field);                                    \
    }                                                                          \
    inline Enum to##Enum(const type::RawPtr &t) {                              \
        return static_cast<Enum>(t->field);                                    \
    }                                                                          \
    inline Enum to##Enum(const type::UniquePtr &t) {                           \
        return static_cast<Enum>(t->field);                                    \
    }

    /// @brief 队伍类型
    enum class Team {
        RED = 0, /**< 红方*/
        BLUE = 1 /**< 蓝方*/
    };
    IFR_INTERFACE_ENUM_CAST(Team, ifr_interface::msg::Team, team)

}// namespace ifr_interface::defs

#endif// IFR_ROS2_CV__PACKAGE_IFR_COMMON__DEFS__H
