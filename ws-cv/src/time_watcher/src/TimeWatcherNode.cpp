#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <ifr_common/ext_funcs.h>
#include <ifr_interface/msg/detail/time_watcher__struct.hpp>
#include <ifr_interface/msg/detail/time_watcher_record__struct.hpp>
#include <mutex>
#include <rclcpp/node.hpp>
#include <rclcpp/publisher.hpp>
#include <rclcpp/qos.hpp>
#include <std_msgs/msg/u_int32.hpp>
#include <unordered_map>
#include <vector>
namespace time_watcher {

    class QueueMap {
        typedef ifr_interface::msg::TimeWatcherRecord::_id_type IdType;
        typedef std::vector<builtin_interfaces::msg::Time> ValueType;
        struct KvType {
            IdType id;
            ValueType val;
            bool has = false;
        };
        static constexpr const int que_size = 100;
        std::unique_ptr<KvType[]> records{new KvType[que_size]};
        std::unordered_map<IdType, int> id_map;
        int index = 0;

        // 计算两个时间戳之间的差异
        builtin_interfaces::msg::Duration calculateDuration(
                const builtin_interfaces::msg::Time &start,
                const builtin_interfaces::msg::Time &end) {
            int64_t diff_sec = end.sec - start.sec;
            int64_t diff_nsec = end.nanosec - start.nanosec;

            // 处理纳秒的借位
            if (diff_nsec < 0) diff_sec--, diff_nsec += 1e9;

            builtin_interfaces::msg::Duration duration;
            duration.sec = static_cast<int32_t>(diff_sec);
            duration.nanosec = static_cast<uint32_t>(diff_nsec);

            return duration;
        }
        ValueType lst_finished;

    public:
        ///放入一个时间戳
        ///@return 是否有完成的时间序列包
        bool put(const IdType &id, const builtin_interfaces::msg::Time &time) {
            const auto itr = id_map.find(id);
            if (itr != id_map.end()) {
                records[itr->second].val.emplace_back(time);
            } else {
                auto &tar = records[index];
                if (!tar.has || tar.id < id) {
                    if (tar.has) id_map.erase(tar.id);
                    lst_finished = std::move(tar.val);
                    tar.id = id, tar.val = {time}, tar.has = true;
                    if (++index == que_size) index = 0;
                    return true;
                }
            }
            return false;
        }
        void get(std::vector<builtin_interfaces::msg::Duration> &times) {
            using Time = builtin_interfaces::msg::Time;
            std::sort(lst_finished.begin(), lst_finished.end(), [](const Time &l, const Time &r) {
                if (l.sec != r.sec)
                    return l.sec < r.sec;
                else
                    return l.nanosec < r.nanosec;
            });
            times.reserve(lst_finished.size() - 1);
            times.clear();
            for (size_t i = 1; i < lst_finished.size(); i++) {
                times.emplace_back(calculateDuration(lst_finished[i - 1], lst_finished[i]));
            }
        }
    };

    ///步骤数分析器, 用于统计一帧数据有多少步骤
    ///@details 一定会大于步骤数, 但缩小可能会延时
    class StepAnalysis {
        typedef ifr_interface::msg::TimeWatcherRecord::_id_type IdType;
        typedef uint32_t CountType;
        static constexpr const int que_size = 100;
        struct Record {
            IdType id = 0;
            CountType count = 0;
            inline void reset(const IdType &id) {
                this->id = id;
                count = 1;
            }
        };
        std::unique_ptr<Record[]> records{new Record[que_size]};
        std::unordered_map<IdType, int> id_map;
        int index = 0;

        CountType max_count;//内部计数器

    public:
        CountType count;//步骤数量

        /// 接收一个记录ID
        inline CountType record(const IdType &id) {
            auto itr = id_map.find(id);
            if (LIKELY(itr != id_map.end())) {
                const auto now = ++records[itr->second].count;
                if (now > max_count) {
                    max_count = now;
                    if (max_count > now) count = now;
                }
            } else {
                auto &tar = records[index];
                if (LIKELY(tar.count)) {
                    id_map.erase(tar.id);
                }
                if (LIKELY(!tar.count || tar.id < id)) {
                    tar.reset(id);
                    id_map.emplace(id, index);
                    if (++index == que_size) {
                        index = 0;
                        count = max_count;
                        max_count = 0;
                    }
                }
            }
            return count;
        }
    };

    class TimeWatcherNode : public rclcpp::Node {
        static constexpr const int que_size = 5;

        std::mutex mtx;
        StepAnalysis sa;
        QueueMap qm;
        rclcpp::Subscription<ifr_interface::msg::TimeWatcherRecord>::SharedPtr sub_time;

        ifr_interface::msg::TimeWatcher msg_tw;
        rclcpp::Publisher<decltype(msg_tw)>::SharedPtr pub_tw;

        std_msgs::msg::UInt32 step_count;

    private:
        typedef std::vector<builtin_interfaces::msg::Time> Times;

    public:
        TimeWatcherNode(const rclcpp::NodeOptions &options)
            : rclcpp::Node("time_watcher", options) {
            sub_time = this->create_subscription<ifr_interface::msg::TimeWatcherRecord>(
                    "/ifr/time_watcher", rclcpp::SensorDataQoS(),
                    std::bind(&TimeWatcherNode::callback, this, std::placeholders::_1));

            pub_tw = this->create_publisher<decltype(msg_tw)>("/ifr/time_watcher/stats", 10);
        }
        void callback(const ifr_interface::msg::TimeWatcherRecord::SharedPtr ptr) {
            std::lock_guard lock(mtx);
            auto steps = sa.record(ptr->id);
            if (qm.put(ptr->id, ptr->time)) {
                msg_tw.steps = steps;
                qm.get(msg_tw.times);
                pub_tw->publish(msg_tw);
            }
        }
    };
}// namespace time_watcher