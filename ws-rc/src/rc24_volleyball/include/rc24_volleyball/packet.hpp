/// 版权所有: 北方工业大学 IFR 实验室 DreamTeam 战队感知组
/// Copyright: North China University of Technology IFR Laboratory DreamTeam Perception Group
/// 网站(Website): https://github.com/ifr-cv
/// 创建者(Creator): ifr-nx-3 <2573580691@qq.com>
#ifndef IFR_ROS2_RC24__PACKAGE_RC24_VOLLEYBALL__PACKET__HPP
#define IFR_ROS2_RC24__PACKAGE_RC24_VOLLEYBALL__PACKET__HPP
#include <cstdint>
#include <ifr_common/crc.h>
namespace rc24_volleyball {
#pragma pack(1)
    /// @brief 向控制组发送的数据包
    struct PkgSend {
        static constexpr const uint8_t HEAD = 0x5D;
        using CRC = crc::CRC8;
        uint8_t head = HEAD;
        uint8_t x, y, z;/// 球相对于相机的偏移量, cm
        uint8_t crc8;
        inline void set(std::array<float, 3> p) {
            x = p[0] * 100;
            y = p[1] * 100;
            z = p[2] * 100;
            CRC::set_crcT(this);
        }
    };
    /// @brief 从控制组读取的数据包
    struct PkgRead {
        static constexpr const uint8_t HEAD = 0x5D;
        using CRC = crc::CRC8;
        uint8_t head;
        uint8_t height;   /// 圆台高度, cm
        uint8_t stage : 2;//比赛阶段, 0 代表未开始, 此阶段将不会进行球检测; 1 代表游戏进行中, 必须球先出现在平面内, 才可进入此阶段
        uint8_t r : 6;    //保留数据
        uint8_t crc8;

        inline bool check() const {
            return head == HEAD && CRC::check_crcT(this);
        }
    };
#pragma pack()
}// namespace rc24_zed_volleyball
#endif// IFR_ROS2_RC24__PACKAGE_RC24_VOLLEYBALL__PACKET__HPP
