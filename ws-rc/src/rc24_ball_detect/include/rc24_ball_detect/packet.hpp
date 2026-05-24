#ifndef xxx
#define xxx
#include "ifr_common/crc.h"
#include <cstdint>
namespace rc24_ball_detect {
#pragma pack(1)
    struct ball_place {
        uint8_t head;      //包头
        uint8_t has_target;//是否有目标 0无 1有
        int16_t yaw;       //yaw的相对角度 * 100
        int16_t y_place;   //球的中心的在图像中y的位置
        uint8_t crc;       //crc8校验

        void set(const double &yaw, const int y, const int has_target) {
            this->head = 0x5A;
            this->yaw = yaw * 100;
            this->has_target = has_target;
            this->y_place = y;
            this->crc = crc::CRC8::summon_crcT(this);
        }
    };

    struct colour_data {
        uint8_t head;       //包头
        uint8_t need_colour;//需要的颜色
        uint8_t crc;        //crc8校验
        void read(const uint8_t head,const uint8_t need_colour, const uint8_t crc){
            this->head  = head;
            this->need_colour = need_colour;
            this->crc = crc;
        }
    };
#pragma pack()
}// namespace rc24_ball_detect
#endif