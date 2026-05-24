/// 版权所有: 北方工业大学 IFR 实验室 DreamTeam 战队感知组
/// Copyright: North China University of Technology IFR Laboratory DreamTeam Perception Group
/// 网站(Website): https://github.com/ifr-cv
/// 创建者(Creator): yuanlu <2573580691@qq.com>
#ifndef IFR_ROS2_RC24__PACKAGE_RC24_ZED_VOLLEYBALL__DBSCAN__HPP
#define IFR_ROS2_RC24__PACKAGE_RC24_ZED_VOLLEYBALL__DBSCAN__HPP


#include <array>
#include <cstddef>
#include <cstdlib>
#include <vector>


namespace rc24_zed_volleyball::dbscan {

    using point2 = std::array<float, 2>;
    using point3 = std::array<float, 3>;

    auto dbscan(std::vector<point2> &data, float eps, int min_pts) -> std::vector<std::vector<size_t>>;
    auto dbscan(std::vector<point3> &data, float eps, int min_pts) -> std::vector<std::vector<size_t>>;
}// namespace rc24_zed_volleyball::dbscan
#endif// IFR_ROS2_RC24__PACKAGE_RC24_ZED_VOLLEYBALL__DBSCAN__HPP
