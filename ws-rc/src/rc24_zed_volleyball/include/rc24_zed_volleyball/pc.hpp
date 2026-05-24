/// 版权所有: 北方工业大学 IFR 实验室 DreamTeam 战队感知组
/// Copyright: North China University of Technology IFR Laboratory DreamTeam Perception Group
/// 网站(Website): https://github.com/ifr-cv
/// 创建者(Creator): yuanlu <2573580691@qq.com>
#ifndef IFR_ROS2_RC24__PACKAGE_RC24_ZED_VOLLEYBALL__PC__HPP
#define IFR_ROS2_RC24__PACKAGE_RC24_ZED_VOLLEYBALL__PC__HPP
#include <ifr_common/ext_funcs.h>
#include <sensor_msgs/msg/detail/point_cloud2__struct.hpp>
#include <sstream>
#include <stdexcept>
namespace rc24_zed_volleyball {

    template<class T>
    [[nodiscard]] FORCE_INLINE T cvtPointField2T(const uint8_t *const val, uint8_t type) {
#define CVT_POINTFIELD_ENUM_CASE(NAME, bit, type)        \
    static_assert(bit == 8 * sizeof(type), "Bad type!"); \
    case sensor_msgs::msg::PointField::NAME##bit:        \
        return static_cast<T>(*reinterpret_cast<const type *>(val));
        switch (type) {
            CVT_POINTFIELD_ENUM_CASE(FLOAT, 32, float)
            CVT_POINTFIELD_ENUM_CASE(FLOAT, 64, double)
            CVT_POINTFIELD_ENUM_CASE(INT, 8, int8_t)
            CVT_POINTFIELD_ENUM_CASE(UINT, 8, uint8_t)
            CVT_POINTFIELD_ENUM_CASE(INT, 16, int16_t)
            CVT_POINTFIELD_ENUM_CASE(UINT, 16, uint16_t)
            CVT_POINTFIELD_ENUM_CASE(INT, 32, int32_t)
            CVT_POINTFIELD_ENUM_CASE(UINT, 32, uint32_t)
        }
        throw std::runtime_error("UNKNOWN PointField Type: " + std::to_string(type));
#undef CVT_POINTFIELD_ENUM_CASE
    }


    template<class T, size_t N = 3>
    FORCE_INLINE void cvtPointCloud2Vector(const sensor_msgs::msg::PointCloud2::SharedPtr &msg, std::vector<std::array<T, N>> &pc,
                                           const std::initializer_list<const char *> field_names = {"x", "y", "z"}) {
        if (field_names.size() != N) throw std::runtime_error("cvtPointCloud2Vector field_names.size() != N: " + std::to_string(field_names.size()) + " != " + std::to_string(N));
        std::vector<std::tuple<size_t, uint8_t>> field_infos;
        field_infos.reserve(field_names.size());
        for (auto itr = field_names.begin(); itr != field_names.end(); ++itr) {
            bool notfound = true;
            for (const auto &[name, off, dt, c]: msg->fields) {
                if (name == *itr) {
                    if (c != 1) throw std::runtime_error("Bad count in PointField: " + std::to_string(c) + ", field: " + name);
                    field_infos.emplace_back(off, dt);
                    notfound = false;
                    break;
                }
            }
            if (notfound) throw std::runtime_error(std::string{"Not Found PointField "} + *itr);
        }
        if (msg->point_step * msg->height * msg->width > msg->data.size()) {
            std::ostringstream oss;
            oss << "Bad PointCloud Data: need = [" << msg->point_step << ", " << msg->height << " * " << msg->width << "] = ";
            oss << (msg->point_step * msg->height * msg->width) << ", pc = " << msg->data.size();
            throw std::runtime_error(oss.str());
        }

        pc.resize(msg->height * msg->width);
        auto ptr = msg->data.data();
        for (auto &point: pc) {
            for (int i = 0; i < N; i++) {
                const auto &[off, dt] = field_infos[i];
                point[i] = cvtPointField2T<T>(ptr + off, dt);
            }
            ptr += msg->point_step;
        }


        // cvtPointField2T<T>()
    }

}// namespace rc24_zed_volleyball
#endif// IFR_ROS2_RC24__PACKAGE_RC24_ZED_VOLLEYBALL__PC__HPP
