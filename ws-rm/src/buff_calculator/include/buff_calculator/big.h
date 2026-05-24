//
// Created by pjj on 25-7-2.
//

#ifndef POWER_CALCULATOR_BIG_H
#define POWER_CALCULATOR_BIG_H
#include <array>
#include <ceres/ceres.h>
#include <chrono>
#include <cmath>
#include <iostream>
#include <memory>
#include <vector>

enum class Convexity {
    UNKNOWN,
    CONCAVE,
    CONVEX
};// 拟合曲线凹凸性


/**
 * @brief 惩罚项，让拟合的参数更加贴近预设的参数
 */
class CostFunctor1 : public ceres::SizedCostFunction<1, 5> {
public:
    CostFunctor1() = default;
    virtual ~CostFunctor1() {
        std::cout<<"CF1 析构"<<std::endl;
    }
    virtual bool Evaluate(double const *const *parameters, double *residuals,
                          double **jacobians) const {
        const double pre = parameters[0][id];
        residuals[0] = pre - truth;
        if (jacobians != nullptr && jacobians[0] != nullptr) {
            for (int i = 0; i < 5; ++i) {
                jacobians[0][i] = i == id ? 1 : 0;
            }
        }
        return true;
    }
    void update(double truth_, int id_) {
        truth = truth_;
        id = id_;
    }
    double truth;
    int id;
};
/**
 * @brief 拟合项
 */
class CostFunctor2 : public ceres::SizedCostFunction<1, 5> {
public:
    CostFunctor2() = default;
    virtual ~CostFunctor2() {
        std::cout<<"CF2 析构"<<std::endl;
    };
    virtual bool Evaluate(double const *const *parameters, double *residuals,
                          double **jacobians) const {
        const double a = parameters[0][0];
        const double w = parameters[0][1];
        const double t0 = parameters[0][2];
        const double b = parameters[0][3];
        const double c = parameters[0][4];
        const double cs = cos(w * (t + t0));
        const double sn = sin(w * (t + t0));
        residuals[0] = -a * cs + b * t + c - y;
        if (jacobians != nullptr && jacobians[0] != nullptr) {
            jacobians[0][0] = -cs;
            jacobians[0][1] = a * (t + t0) * sn;
            jacobians[0][2] = a * w * sn;
            jacobians[0][3] = t;
            jacobians[0][4] = 1;
        }
        return true;
    }
    void update(double t_, double y_) {
        t = t_;
        y = y_;
    }
    double t, y;
};
class Big {
    std::vector<std::pair<double, double>> m_fitData;// 拟合数据
    Convexity m_convexity;                           // 拟合数据凹凸性
    std::array<double, 5> m_params;                  // 拟合参数
public:
    double predict(int64_t now, double delay);
    void add_fitdata(double time, double angle) {
        m_fitData.emplace_back(time, std::abs(angle));
    }
    std::pair<double, double> get_fitdata() {
        if (m_fitData.size() == 0)throw std::runtime_error("Empty FitData");
        return m_fitData.back();
    }
    std::array<double, 5>
    ransacFitting(const std::vector<std::pair<double, double>> &data,
                  Convexity convexity);

    std::array<double, 5>
    leastSquareEstimate(const std::vector<std::pair<double, double>> &points,
                        const std::pair<size_t, size_t> pointsRange,
                        const std::array<double, 5> &params, Convexity convexity);
    double get_big_speed(double time) {
        return m_params[0] * m_params[1] * std::sin(m_params[1] * (time + m_params[2])) +
               m_params[3];
    }
    std::array<double, 5> get_m_params() { return m_params; }

    Big();

    void reset()
    {
        m_fitData.clear();
        m_convexity = Convexity::UNKNOWN;
    }

private:
    ceres::SoftLOneLoss lossFunction{0.1};
    std::vector<std::unique_ptr<CostFunctor2>> costFunction;
    CostFunctor1 costFunction1, costFunction2, costFunction3;
    ceres::Solver::Options options;
    ceres::Problem::Options probOpt;
    ceres::Solver::Summary summary;
};

/**
 * @brief 得到大符角度，注意这里是利用参数计算出来的，相对于第一次识别的角度
 * @param[in] time          时间
 * @param[in] params        参数
 * @return double
 */
inline double getAngleBig(const double time,
                          const std::array<double, 5> &params) noexcept {
    return -params[0] * std::cos(params[1] * (time + params[2])) +
           params[3] * time + params[4];
}

/**
 * @brief 得到大符旋转角度，这里是相对于最后一次识别，预测的旋转角
 * @param[in] distance      到装甲板中心的距离
 * @param[in] bulletSpeed   弹速
 * @param[in] params        参数
 * @param[in] compansate    补偿
 * @param[in] frameTime     最后一次识别的时间戳
 * @return double
 */
inline double getRotationAngleBig(double distance, double bulletSpeed,
                                  const std::array<double, 5> &params,
                                  double compansate,
                                  int64_t frameTime) noexcept {
    double predictTime{distance / bulletSpeed + (frameTime + compansate) * 1e-3};
    double currentTime{frameTime * 1e-3};
    return getAngleBig(predictTime, params) - getAngleBig(currentTime, params);
}

#endif// POWER_CALCULATOR_BIG_H