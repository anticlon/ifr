/// 版权所有: 北方工业大学 IFR 实验室 DreamTeam 战队感知组
/// Copyright: North China University of Technology IFR Laboratory DreamTeam Perception Group
/// 网站(Website): https://github.com/ifr-cv
/// 创建者(Creator): yuanlu <2573580691@qq.com>
#ifndef IFR_ROS2_RC24__PACKAGE_RC24_DOG_ARUCO__PACKET__HPP
#define IFR_ROS2_RC24__PACKAGE_RC24_DOG_ARUCO__PACKET__HPP
#include <array>
#include <cstddef>
#include <cstdint>
#include <ifr_common/crc.h>
#include <limits>
#include <rc_serial_lib/serial.hpp>
#include <serial/serial.h>
namespace rc24_dog_aruco::packet {
#pragma pack(1)
    struct PkgTag {
        uint8_t id;
        float distance;
        float yaw;
        PkgTag(uint8_t id = {}, float yaw = {}, float distance = {})
            : id(std::move(id)), yaw(std::move(yaw)), distance(std::move(distance)) {
        }
        void set(const uint8_t &id, const float &yaw, const float &distance) {
            this->id = id;
            this->yaw = yaw;
            this->distance = distance;
        }
        void reset() {
            this->id = -1;
            this->yaw = 0;
            this->distance = 0;
        }
    };
    struct Pkg {
        using CRC = crc::CRC16;
        static constexpr const uint8_t HEAD = 0x5d;
        static constexpr const size_t TagN = 4;
        uint8_t head = HEAD;
        std::array<PkgTag, TagN> tags;
        uint16_t crc16;
        void finish() {
            head = HEAD;
            CRC::set_crcT(this);
        }
    };

    // struct PkgTag {
    //     double yaw{};
    //     double distance = std::numeric_limits<double>::max();

    //     void set(const double &yaw, const double &distance) {
    //         this->yaw = yaw;
    //         this->distance = distance;
    //     }
    // };


    // /// @brief 数据包(仅包头)
    // /// @details 应另准备一个缓冲区, 在得到有多少个tag后，使用getSize设置缓冲区大小, 然后将首字节解释为PkgHead, 调用init, 最后使用set和finish进行设置
    // struct PkgHead {
    //     static constexpr const uint8_t HEAD = 0x5D;
    //     using CRC = crc::CRC16;
    //     uint8_t head = HEAD;

    //     uint16_t mask;


    //     PkgHead() = default;

    //     void init() {
    //         head = HEAD;
    //         mask = 0;
    //     }

    //     /// @brief 设置数据tag
    //     /// @param id tag id(应该递增)
    //     /// @param idx tag 是第几个
    //     void set(const uint16_t &id, const uint16_t &idx, const PkgTag &tag) {
    //         mask |= 1 << id;
    //         std::memcpy(reinterpret_cast<uint8_t *>(this) + sizeof(PkgHead) + idx * sizeof(PkgTag), &tag, sizeof(tag));
    //     }
    //     /// @brief 结束数据包
    //     void finish(int num) {
    //         CRC::set_crc(reinterpret_cast<uint8_t *>(this), getSize(num));
    //     }
    //     static constexpr size_t getSize(int num) {
    //         return sizeof(PkgHead) + num * sizeof(PkgTag) + sizeof(CRC::crcT);
    //     }
    // };
    // static auto empty_send() {
    //     static constexpr const auto SIZE = PkgHead::getSize(0);
    //     std::array<uint8_t, SIZE> pkg;
    //     auto head = reinterpret_cast<PkgHead *>(&pkg);
    //     head->init();
    //     head->finish(0);
    //     return pkg;
    // }
#pragma pack()
}// namespace rc24_dog_aruco::packet
#endif// IFR_ROS2_RC24__PACKAGE_RC24_DOG_ARUCO__PACKET__HPP
