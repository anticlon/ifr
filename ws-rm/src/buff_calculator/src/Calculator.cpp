//
// Created by pjj on 25-7-2.
//

#include "buff_calculator/Calculator.h"
#include <cstdint>

/**
 * @brief 角度解算
 */
void Calculator::angleCal(double x, double y) {
  // 计算相对于第一次检测旋转的角度 angelAbs
  double angleAbs{std::atan2(y, x) - m_angle_frist};
  // 减去上一次得到的角度，得到相对于上一次检测旋转的角度
  double angleMinus{angleAbs - m_angleLast};
  m_angleLast = angleAbs;
  // 用这个角度除以两片扇叶的夹角，得到装甲板切换数，并计算总的装甲板切换数
  int shift = static_cast<int>(std::round(angleMinus / One_angle));
  m_totalShift += shift;
  // 用 angelAbs 减去装甲板切换的角度，即可得到连续的角度
  m_angleRel = angleAbs - m_totalShift * One_angle;
  time_sec = std::chrono::duration_cast<std::chrono::nanoseconds>(
                        m_frameTime - m_startTime)
                        .count() *
                    1e-9;
  // 存储相对于第一次识别的时间间隔和角度的绝对值，日后进行拟合
  if (m_mode == Mode::BIG) {
    big.add_fitdata(time_sec, std::abs(m_angleRel));
  }
}

/**
 * @brief 旋转方向解算
 */
void Calculator::directionCal() {
  if (m_direction == Direction::UNKNOWN || m_direction == Direction::STABLE) {
    m_directionData.emplace_back(m_angleRel);
    if ((int)m_directionData.size() >= 20) {
      // 计算角度差并投票
      int stable = 0, anti = 0, clockwise = 0;
      for (size_t i = 0; i < m_directionData.size() / 2; ++i) {
        auto temp{m_directionData.at(i + m_directionData.size() / 2) -
                  m_directionData.at(i)};
        if (temp > +1.5e-2) {
          clockwise++;
        } else if (temp < -1.5e-2) {
          anti++;
        } else {
          stable++;
        }
      }
      // 得票数最多的为对应旋转方向
      if (int temp{std::max({stable, clockwise, anti})}; temp == clockwise) {
        m_direction = Direction::CLOCKWISE;
      } else if (temp == anti) {
        m_direction = Direction::ANTI_CLOCKWISE;
      } else {
        m_direction = Direction::STABLE;
      }
    }
  }
}

double Calculator::calculate(double x, double y,
                      std::chrono::system_clock::time_point time, double delay,
                      int mode) {
  m_frameTime = time;
  if (m_firstDetect) {
    m_angle_frist = std::atan2(y, x);
    m_firstDetect = false;
    m_startTime = m_frameTime;
  }
  getmode(mode);
  double angle = 0;
  angleCal(x, y);
  directionCal();
  double m_time = std::chrono::duration_cast<std::chrono::nanoseconds>(
                      m_frameTime - m_startTime)
                      .count() *
                  1e-9;
  if (m_mode == Mode::SMALL) {
    angle = small_power_speed * delay; // 延迟乘以小符固定速度
  } else if (m_mode == Mode::BIG) {
    angle = big.predict(m_time, delay);
    big_speed = big.get_big_speed(m_time);
  }
  if (m_direction == Direction::ANTI_CLOCKWISE) { // 逆时针
    angle = -angle;
  }
  return angle;
}
