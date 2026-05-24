//
// Created by pjj on 25-7-2.
//

#ifndef POWER_CALCULATOR_CALCULATOR_H
#define POWER_CALCULATOR_CALCULATOR_H
#include "big.h"
#include <algorithm>
#include <chrono>
#include <mutex>
#include <shared_mutex>

#define small_power_speed (M_PI / 3)
#define One_angle (72 / 180.0 * M_PI)
enum class Direction { UNKNOWN, STABLE, ANTI_CLOCKWISE, CLOCKWISE }; // 旋转方向
enum class Mode { SMALL, BIG }; // 模式：小符，大符

class Calculator {

  Direction m_direction;               // 旋转方向
  std::vector<double> m_directionData; // 计算旋转方向的数据
  Mode m_mode;                         // 模式
  bool m_firstDetect = true;
  std::chrono::system_clock::time_point m_frameTime; // 当前帧的时间戳
  std::chrono::system_clock::time_point m_startTime; // 开始的时间戳
  double time_sec;  //时间差值
  double
      m_angleRel; // 这一帧相对于第一帧的旋转角度（去除了装甲板切换的之后的数据）
  double m_angle_frist;
  double m_angleLast; // 上一帧相对于第一帧的旋转角度（不考虑装甲板切换
  int m_totalShift;                  // 总体的装甲板切换数
  double big_speed;                  //大符预测角速度
  void angleCal(double x, double y); // 计算旋转角度
  void directionCal();               // 计算旋转方向
  std::shared_mutex m_mutex;

public:
  Big big;
  double calculate(double x, double y, std::chrono::system_clock::time_point time,
            double delay, int mode);
  void getmode(int mode) {
    if (mode == 0)
      this->m_mode = Mode::SMALL;
    else if (mode == 1)
      this->m_mode = Mode::BIG;
  }                                           // 获取模式
  double get_bigspeed() { return big_speed;} // 获取大符预测角速度
  double get_anglerel(){return m_angleRel;}
  std::chrono::system_clock::time_point get_start_time(){return m_startTime;}
  //double get_angle(){return angle;}
  Direction get_direction(){return m_direction;}
  double get_time_sec(){return time_sec;}
  void reset() 
  {
    m_firstDetect = true;
    m_angle_frist = 0;
    m_totalShift = 0;
    m_directionData.clear();
    m_direction = Direction::UNKNOWN;
    big.reset();
  }
};

#endif // POWER_CALCULATOR_CALCULATOR_H