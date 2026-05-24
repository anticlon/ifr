/// 版权所有: 北方工业大学 IFR 实验室 DreamTeam 战队感知组
/// Copyright: North China University of Technology IFR Laboratory DreamTeam Perception Group
/// 网站(Website): https://github.com/ifr-cv
/// 创建者(Creator): yuanlu <2573580691@qq.com>
#ifndef IFR_ROS2_RC24__PACKAGE_RC24_BALL_DETECT__TIME_WATCHER__HPP
#define IFR_ROS2_RC24__PACKAGE_RC24_BALL_DETECT__TIME_WATCHER__HPP
#include "rc24_ball_detect/common.hpp"
#include <atomic>
#include <cassert>
#include <chrono>
#include <limits>
#include <mutex>
#include <vector>
namespace rc24_ball_detect::util {

    /// @brief 记录时间使用信息
    /// @details 包括: 调用次数, 总耗时, 最大耗时, 最小耗时
    /// @details 单位: ms
    class TimeUseInfo {
        IFR_CLS_NCMC_P(TimeUseInfo)
        using TimeUnit = std::chrono::milliseconds;

    private:
        std::atomic_uintmax_t _cnt;// 次数
        std::atomic_uintmax_t _tot;// 总耗时ms
        std::atomic_uintmax_t _max;// 最大耗时ms
        std::atomic_uintmax_t _min;// 最小耗时ms

        const bool _record_all;
        std::vector<uintmax_t> _all_time;
        std::mutex _mtx;

    public:
        TimeUseInfo(bool record_all = false)
            : _record_all(record_all) { reset(); }
        /// @brief 更新一次时间
        void update(const TimeUnit &duration) {
            uintmax_t d = duration.count();
            if (_record_all) {
                std::lock_guard lock(_mtx);
                _all_time.emplace_back(d);
            }
            _cnt.fetch_add(1, std::memory_order_relaxed);
            _tot.fetch_add(d, std::memory_order_relaxed);

            uintmax_t now_max = _max.load(std::memory_order_relaxed);
            while (now_max < d && !_max.compare_exchange_weak(now_max, d, std::memory_order_acq_rel, std::memory_order_relaxed))
                ;

            uintmax_t now_min = _min.load(std::memory_order_relaxed);
            while (now_min > d && !_min.compare_exchange_weak(now_min, d, std::memory_order_acq_rel, std::memory_order_relaxed))
                ;
        }
        /// @brief 重置
        void reset() {
            _cnt = 0;
            _tot = 0;
            _max = std::numeric_limits<uintmax_t>::min();
            _min = std::numeric_limits<uintmax_t>::max();
            _all_time.clear();
        }

        [[nodiscard]] inline auto &all() { return _all_time; }
        [[nodiscard]] inline const auto &all() const { return _all_time; }
        [[nodiscard]] inline auto count() const { return _cnt.load(std::memory_order_relaxed); }
        [[nodiscard]] inline auto duration_total() const { return _tot.load(std::memory_order_relaxed); }
        [[nodiscard]] inline auto duration_max() const { return _max.load(std::memory_order_relaxed); }
        [[nodiscard]] inline auto duration_min() const { return _min.load(std::memory_order_relaxed); }
        [[nodiscard]] inline double duration_avg() const {
            auto count = _cnt.load(std::memory_order_relaxed);
            auto total = _tot.load(std::memory_order_relaxed);
            return count == 0 ? 0.0 : static_cast<double>(total) / count;
        }
    };


    class TimeRecorder {
    private:
        TimeUseInfo &info;
        std::chrono::steady_clock::time_point startTime;

    public:
        explicit TimeRecorder(TimeUseInfo &info) : info(info), startTime(std::chrono::steady_clock::now()) {}
        explicit TimeRecorder(TimeUseInfo::SharedPtr info)
            : info(((assert(info)), *info)), startTime(std::chrono::steady_clock::now()) {}

        ~TimeRecorder() {
            auto endTime = std::chrono::steady_clock::now();
            auto duration = std::chrono::duration_cast<std::chrono::milliseconds>(endTime - startTime);
            info.update(duration);
        }
    };

}// namespace rc24_ball_detect::util

#endif// IFR_ROS2_RC24__PACKAGE_RC24_BALL_DETECT__TIME_WATCHER__HPP
