#ifndef IFR_ROS2_CV__PACKAGE_IFR_WATCHER__CPU_WATCHER__HPP
#define IFR_ROS2_CV__PACKAGE_IFR_WATCHER__CPU_WATCHER__HPP
#include "ifr_common/common.h"
#include "ifr_interface/msg/cpu_watcher_info_array.hpp"
#include "ifr_interface/srv/thread_info.hpp"
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <ctime>
#include <filesystem>
#include <rclcpp/node.hpp>
#include <rclcpp/publisher.hpp>
#include <shared_mutex>
#include <type_traits>
#include <unistd.h>
#include <unordered_set>


namespace ifr_watcher::cpu {
    static_assert(__OS__ == __OS_Linux__, "[ifr_watcher::cpu] Can only work under Linux");
    namespace fs = std::filesystem;
    using clock = std::chrono::high_resolution_clock;
    using namespace std::literals;
    using SrvRegister = ifr_interface::srv::ThreadInfo;
    using MsgCpuInfo = ifr_interface::msg::CpuWatcherInfo;
    using MsgCpuInfos = ifr_interface::msg::CpuWatcherInfoArray;

    struct Info {
        fs::path path;
        long utime, stime;
        clock::time_point time;

        MsgCpuInfo msg;

        /// @brief 进程构建
        Info(const std::string &name, pid_t pid);
        /// @brief 线程构建
        Info(const std::string &name, pid_t pid, pid_t tid);
        /// @brief 线程构建
        Info(const SrvRegister::Request::SharedPtr &reg);
        /// @brief 搜索构建
        Info(pid_t pid, pid_t tid);

        inline bool operator==(const Info &other) const {
            return msg.pid == other.msg.pid && msg.tid == other.msg.tid;
        }
    };
    struct Info_hash {
        inline std::size_t operator()(const Info &pair) const {
            static_assert(sizeof(pair.msg.pid) == 4, "pid_t size != 4, need other impl");
            static_assert(sizeof(pair.msg.tid) == 4, "pid_t size != 4, need other impl");
            return (static_cast<int64_t>(pair.msg.pid) << 32) | pair.msg.tid;
        }
    };

    class RegisterClient {
        rclcpp::Client<SrvRegister>::SharedPtr client;
        rclcpp::TimerBase::SharedPtr timer;
        SrvRegister::Request::SharedPtr request;

    public:
        RegisterClient() = default;

        void init(const std::string &name, rclcpp::Node *node, std::chrono::duration<long> d = 5s);
        void init(const std::string &name, rclcpp::Node::SharedPtr node, std::chrono::duration<long> d = 5s);

        /// @brief 创建注册客户端, 定时向CPU WATCHER推送自身线程信息
        /// @details 将会注册一个Client和一个Timer
        /// @param name 注册名称
        /// @param node 被注册的节点, 将会注册一个Client和一个Timer
        /// @param d 发送频率, 默认5s
        RegisterClient(const std::string &name, rclcpp::Node *node, std::chrono::duration<long> d = 5s) { init(name, node, d); }

        /// @brief 创建注册客户端, 定时向CPU WATCHER推送自身线程信息
        /// @details 将会注册一个Client和一个Timer
        /// @param name 注册名称
        /// @param node 被注册的节点, 将会注册一个Client和一个Timer
        /// @param d 发送频率, 默认5s
        RegisterClient(const std::string &name, rclcpp::Node::SharedPtr node, std::chrono::duration<long> d = 5s) { init(name, node, d); }

        /// @brief 更新线程信息
        /// @details 使用 getpid gettid 获取当前线程信息
        template<bool just_first=true>
        inline RegisterClient &update() {
            if constexpr (just_first){
                if (request->pid>0)return *this;
            }
            update(getpid(), gettid());
            return *this;
        }

        /// @brief 更新线程信息
        inline RegisterClient &update(pid_t pid, pid_t tid) {
            request->set__pid(pid).set__tid(tid);
            return *this;
        }

        /// @brief 获取实际注册名称
        inline auto get_name() const { return request->name; }
        inline auto get_pid() const { return request->pid; }
        inline auto get_tid() const { return request->tid; }

        /// @brief 尝试发送一次更新
        /// @returns 是否尝试发送数据
        /// @note 返回值为true并不代表成功发送/成功注册, 仅代表发现了服务并发送
        bool send();
    };

    /// @brief CPU使用监视器
    class Watcher : public rclcpp::Node {
        std::unordered_set<Info, Info_hash> infos;///< 内部信息
        std::shared_mutex mtx;                    ///< 读写锁
        MsgCpuInfos msg_cpuInfos;                 ///< 发布信息
        rclcpp::Service<SrvRegister>::SharedPtr srv_register;
        rclcpp::TimerBase::SharedPtr timer;
        rclcpp::Publisher<MsgCpuInfos>::SharedPtr pub_cpuInfos;

        /// @brief 注册服务回调
        void srv_register_handler(const SrvRegister::Request::SharedPtr req,
                                  SrvRegister::Response::SharedPtr resp);

        /// @brief 定时器回调
        void timer_handler();

        /// @brief 更新CPU使用情况
        bool update_usage(Info &info);

    public:
        Watcher(const rclcpp::NodeOptions &options);

    private:
        RegisterClient cpu_watcher{"node", this};
        static constexpr const std::size_t READ_BUF_SIZE = 8192;
        std::shared_ptr<char[]> read_buf{new char[READ_BUF_SIZE]};
    };


}// namespace ifr_watcher::cpu
#endif// IFR_ROS2_CV__PACKAGE_IFR_WATCHER__CPU_WATCHER__HPP
