//
// Created by pjj on 25-7-2.
//
#include "buff_calculator/big.h"
#include <algorithm>
#include <ceres/types.h>
#include <cstddef>
#include <random>

/**
 * @brief 凹凸性计算
 * @param[in] data          角度数据
 * @return Convexity
 */
Convexity getConvexity(const std::vector<std::pair<double, double>> &data) {
    auto first{data.begin()}, last{data.end() - 1};
    double slope{(last->second - first->second) / (last->first - first->first)};
    double offset{(first->second * last->first - last->second * first->first) /
                  (last->first - first->first)};
    int concave{0}, convex{0};
    for (const auto &i: data) {
        if (slope * i.first + offset > i.second) {
            concave++;
        } else {
            convex++;
        }
    }
    const int standard{static_cast<int>(data.size() * 0.75)};
    return concave > standard  ? Convexity::CONCAVE
           : convex > standard ? Convexity::CONVEX
                               : Convexity::UNKNOWN;
}
/**
 * @brief ransac 算法，返回拟合参数
 * @param[in] data          角度数据
 * @param[in] convexity     凹凸性
 * @return std::array<double, 5>
 */
std::array<double, 5> Big::ransacFitting(const std::vector<std::pair<double, double>> &data, Convexity convexity) {
    // inliers 为符合要求的点，outliers 为不符合要求的点
    std::vector<std::pair<double, double>> inliers, outliers;
    // 初始时，inliers 为全部点
    inliers.assign(data.begin(), data.end());
    // 迭代次数
    int iterTimes{data.size() < 400 ? 200 : 20};
    // 初始参数
    std::array<double, 5> params{0.46, 1.942, 0, 1.1775, 0};
    std::default_random_engine eng(std::chrono::system_clock::now().time_since_epoch().count());
    for (int i = 0; i < iterTimes; ++i) {
        std::pair<size_t, size_t> sampleRange;
        // 如果数据点较多，则将数据打乱，取其中一部分
        if (inliers.size() > 400) {
            std::shuffle(inliers.begin(), inliers.end() - 100, eng);
            //sample.assign(inliers.end() - 200, inliers.end());
            sampleRange = {inliers.size() - 200, inliers.size()};
        } else {
            // sample.assign(inliers.begin(), inliers.end());
            sampleRange = {0, inliers.size()};
        }
        // 进行拟合
        params = leastSquareEstimate(inliers, sampleRange, params, convexity);

        // 如果数据量较大，则对点进行筛选
        if (data.size() > 800) {
            // 对 inliers 每一个计算误差
            std::vector<std::tuple<size_t, double>> errors;
            errors.reserve(inliers.size());
            for (size_t i = 0; i < inliers.size(); ++i) {
                errors.emplace_back(i, std::abs(inliers[i].second - getAngleBig(inliers[i].first, params)));
            }
            auto nth = errors.begin() + static_cast<size_t>(errors.size() * 0.95);
            using ErrRef = const std::tuple<size_t, double> &;
            std::nth_element(errors.begin(), nth, errors.end(), [](ErrRef a, ErrRef b) {
                return std::get<1>(a) < std::get<1>(b);
            });
            std::sort(nth, errors.end(), [](ErrRef a, ErrRef b) {
                return std::get<0>(a) < std::get<0>(b);// 对大于阈值的索引排序
            });

            const auto nowOutliersSize = outliers.size();
            // 剔除 inliers 中不符合要求的点
            {
                size_t insert = 0, current = 0;
                for (auto itr = nth; itr != errors.end(); ++itr) {
                    const auto remove_idx = std::get<0>(*itr);
                    if (remove_idx < inliers.size() - 100) {
                        std::move(inliers.begin() + current, inliers.begin() + remove_idx, inliers.begin() + insert);
                        insert += remove_idx - current;
                        current = remove_idx + 1;
                        outliers.emplace_back(inliers[remove_idx]);
                    }
                }
                // 移动最后100个元素
                std::move(inliers.end() - 100, inliers.end(), inliers.begin() + insert);
                inliers.resize(insert + 100);
            }


            // 将 outliers 中符合要求的点加进来
            if (nowOutliersSize > 0) {
                const double threshold = std::get<1>(*nth);
                std::vector<bool> outlier_ok;
                outlier_ok.reserve(nowOutliersSize);
                size_t added = 0;
                for (size_t i = 0; i < nowOutliersSize; ++i) {
                    const auto ok = std::abs(outliers[i].second - getAngleBig(outliers[i].first, params)) < threshold;
                    outlier_ok.emplace_back(ok);
                    if (ok) added++;
                }
                //向inliers头部添加added个(假)元素, 并随后填充
                inliers.insert(inliers.begin(), added, std::make_pair(0, 0));

                size_t insert = 0, current = 0;
                added = 0;
                for (size_t i = 0; i < nowOutliersSize; ++i) {
                    if (outlier_ok[i]) {
                        std::move(outliers.begin() + current, outliers.begin() + i, inliers.begin() + insert);
                        insert += i - current;
                        current = i + 1;
                        inliers[added++] = outliers[i];
                    }
                }
                // 移动nowOutliersSize之后的元素
                std::move(outliers.begin() + nowOutliersSize, outliers.end(), outliers.begin());
                outliers.resize(outliers.size() - nowOutliersSize);
            }
        }
    }
    // 返回之前对所有 inliers 再拟合一次
    return params;
}
/**
 * @brief 最小二乘拟合，返回参数列表
 * @param[in] points        数据点
 * @param[in] params        初始参数
 * @param[in] convexity     凹凸性
 * @return std::array<double, 5>
 */
std::array<double, 5>
Big::leastSquareEstimate(const std::vector<std::pair<double, double>> &points, const std::pair<size_t, size_t> pointsRange,
                         const std::array<double, 5> &params,
                         Convexity convexity) {
    std::array<double, 5> ret = params;
    ceres::Problem problem(probOpt);
    const auto pointSize = pointsRange.second - pointsRange.first;
    if (pointSize > costFunction.size()) {
        costFunction.reserve(pointSize);
        for (size_t i = costFunction.size(); i < pointSize; i++) {
            costFunction.emplace_back(std::make_unique<CostFunctor2>());
        }
    }
    for (size_t i = pointsRange.first; i < pointsRange.second; i++) {
        auto& cf = costFunction[i-pointsRange.first];
        cf->update(points[i].first, points[i].second);
        problem.AddResidualBlock(cf.get(), &lossFunction, ret.begin());
    }
    std::array<double, 3> omega;
    if (pointSize < 100) {
        // 在数据量较小时，可以利用凹凸性定参数边界
        if (convexity == Convexity::CONCAVE) {
            problem.SetParameterUpperBound(ret.begin(), 2, -2.8);
            problem.SetParameterLowerBound(ret.begin(), 2, -4);
        } else if (convexity == Convexity::CONVEX) {
            problem.SetParameterUpperBound(ret.begin(), 2, -1.1);
            problem.SetParameterLowerBound(ret.begin(), 2, -2.3);
        }
        omega = {10., 1., 1.};
    } else {
        // 而数据量较多后，则不再需要凹凸性辅助拟合
        omega = {60., 50., 50.};
    }
    ceres::HuberLoss huberLoss(0.1);
    costFunction1.update(ret[0], 0);
    ceres::ScaledLoss lossFunction1{&huberLoss, omega[0], ceres::DO_NOT_TAKE_OWNERSHIP};
    problem.AddResidualBlock(&costFunction1, &lossFunction1, ret.begin());
    costFunction2.update(ret[1], 1);
    ceres::ScaledLoss lossFunction2{&huberLoss, omega[1], ceres::DO_NOT_TAKE_OWNERSHIP};
    problem.AddResidualBlock(&costFunction2, &lossFunction2, ret.begin());
    costFunction3.update(ret[3], 3);
    ceres::ScaledLoss lossFunction3{&huberLoss, omega[2], ceres::DO_NOT_TAKE_OWNERSHIP};
    problem.AddResidualBlock(&costFunction3, &lossFunction3, ret.begin());
    ceres::Solve(options, &problem, &summary);
    return ret;
}
Big::Big() {
    options.linear_solver_type = ceres::DENSE_QR;
    options.max_num_iterations = 50;
    options.minimizer_progress_to_stdout = false;
    options.check_gradients = false;
    options.gradient_check_relative_precision = 1e-4;
    probOpt.cost_function_ownership = ceres::DO_NOT_TAKE_OWNERSHIP;
    probOpt.loss_function_ownership = ceres::DO_NOT_TAKE_OWNERSHIP;
}

double Big::predict(int64_t now, double delay) {
    if (m_fitData.size() < (size_t) 2 * 20) {
        m_convexity = getConvexity(m_fitData);
    }
    // 利用 ransac 算法计算参数
    m_params = ransacFitting(m_fitData, m_convexity);
    if (m_fitData.size() > (size_t) 1200) {
        m_fitData.erase(m_fitData.begin(),
                        m_fitData.begin() + m_fitData.size() / 2);
    }
    return getAngleBig(delay + now, m_params) - getAngleBig(now, m_params);
}