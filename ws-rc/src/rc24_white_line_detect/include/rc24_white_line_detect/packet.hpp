#ifndef IFR_ROS2_RC24_WHITE_LINE_DETECT_SERIAL_HPP
#define IFR_ROS2_RC24_WHITE_LINE_DETECT_SERIAL_HPP
#include <array>
#include <cstddef>
#include <cstdint>
#include <ifr_common/crc.h>
#include <limits>
#include <rc_serial_lib/serial.hpp>
#include <serial/serial.h>
namespace rc24_white_line_detect::packet {
#pragma pack(1)
    struct Pkgline {
        double y;
        Pkgline() : y(0) {}
        Pkgline(double y) : y(y) {}
        void set(double y) {
            this->y = y;
        }

        void reset() {
            this->y = 0;
        }
    };

    struct Pkg {
        static constexpr const uint8_t HEAD = 0x5D;
        static constexpr const uint8_t LineN = 4;
        using CRC = crc::CRC16;
        CRC::crcT crc;
        std::array<Pkgline, LineN> lines;
        uint16_t crc16;
        uint8_t head = HEAD;
        void finish() {
            head = HEAD;
            CRC::set_crcT(this);
        }
    };
#pragma pack()

}// namespace rc24_white_line_detect::packet


#endif