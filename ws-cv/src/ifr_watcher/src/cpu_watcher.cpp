#include "ifr_watcher/cpu_watcher.hpp"
#include "ifr_watcher/files.hpp"
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <mutex>
#include <opencv2/core/base.hpp>
#include <rclcpp/logging.hpp>
#include <rclcpp/qos.hpp>
#include <sched.h>
#include <shared_mutex>
#include <sstream>
#include <string>
#include <sys/syscall.h>
#include <unistd.h>
namespace ifr_watcher::cpu {
    static const fs::path root = "/";
    Info::Info(const std::string &name, pid_t pid)
        : path(root / "proc" / std::to_string(pid) / "stat"),
          utime(0), stime(0), time(0s) {
        msg.name.emplace_back(name);
        msg.set__pid(pid).set__tid(-1).set__usage(-1);
    }
    Info::Info(const std::string &name, pid_t pid, pid_t tid)
        : path(root / "proc" / std::to_string(pid) / "task" / std::to_string(tid) / "stat"),
          utime(0), stime(0), time(0s) {
        msg.name.emplace_back(name);
        msg.set__pid(pid).set__tid(tid).set__usage(-1);
    }
    Info::Info(const SrvRegister::Request::SharedPtr &reg)
        : Info(reg->name, reg->pid, reg->tid) {
    }
    Info::Info(pid_t pid, pid_t tid) {
        msg.set__pid(pid).set__tid(tid);
    }

    Watcher::Watcher(const rclcpp::NodeOptions &options)
        : rclcpp::Node("ifr_cpu_watcher", options) {
        RCLCPP_INFO(this->get_logger(), "Starting cpu watcher");
        using namespace std::placeholders;
        srv_register = this->create_service<SrvRegister>(
                "/ifr/watcher/cpu/register",
                std::bind(&Watcher::srv_register_handler, this, _1, _2));

        rcl_interfaces::msg::ParameterDescriptor _period;
        {
            _period.name = "period";
            _period.description = "Update And Publish Timer Period";
            _period.read_only = true;
            rcl_interfaces::msg::IntegerRange range;
            range.from_value = 10, range.to_value = 1000 * 60;
            _period.integer_range.push_back(range);
        }
        auto period = this->declare_parameter(_period.name, 1000, _period);

        timer = rclcpp::create_timer(
                this, get_clock(), std::chrono::milliseconds(period),
                std::bind(&Watcher::timer_handler, this));

        pub_cpuInfos = this->create_publisher<MsgCpuInfos>("/ifr/watcher/cpu/infos", rclcpp::SensorDataQoS());

        RCLCPP_INFO_STREAM(this->get_logger(), "period: " << period << " ms");
        RCLCPP_INFO_STREAM(this->get_logger(), "topic: " << pub_cpuInfos->get_topic_name());
        RCLCPP_INFO(this->get_logger(), "Success start cpu watcher!");
    }

    void Watcher::srv_register_handler(const SrvRegister::Request::SharedPtr req,
                                       SrvRegister::Response::SharedPtr resp) {
        resp->val = false;
        Info id_finder{req->pid, req->tid};
        {
            std::shared_lock lock(mtx);
            const auto &info = infos.find(id_finder);
            if (info != infos.end()) {
                for (const auto &name: info->msg.name) {
                    if (name == req->name) {
                        return;
                    }
                }
            }
        }
        std::unique_lock lock(mtx);
        const auto &info = infos.find(id_finder);
        if (info == infos.end()) {
            infos.emplace(req);
            RCLCPP_INFO_STREAM(this->get_logger(), "Successfully registered new thread CPU monitoring: [" << req->name << "] / " << req->pid << " / " << req->tid);
        } else {
            for (const auto &name: info->msg.name)
                if (name == req->name) return;
            const_cast<MsgCpuInfo &>(info->msg).name.push_back(req->name);
            RCLCPP_INFO_STREAM(this->get_logger(), "Successfully added new ownership to existing thread CPU monitoring: [" << req->name << "] / " << req->pid << " / " << req->tid);
        }
        resp->val = true;
    }
    void Watcher::timer_handler() {
        msg_cpuInfos.infos.clear();
        {
            std::shared_lock lock(mtx);
            for (auto itr = infos.begin(); itr != infos.end();) {
                if (update_usage(const_cast<Info &>(*itr))) {
                    ++itr;
                } else {
                    itr = infos.erase(itr);
                }
            }
            for (const auto &info: infos)
                msg_cpuInfos.infos.emplace_back(info.msg);
        }
        pub_cpuInfos->publish(msg_cpuInfos);
    }
    bool Watcher::update_usage(Info &info) {
        if (!fs::is_regular_file(info.path)) return false;

        auto buf = read_buf.get();
        FILE *file = fopen(info.path.c_str(), "rb");
        if (!file) return false;
        const auto now = clock::now();
        const auto len = fread(buf, 1, READ_BUF_SIZE, file);
        fclose(file);
        if (len == 0) return false;
        ifr_watcher::files::StatFile stat;
        std::istringstream s({buf, len});
        stat.read(s);

        const double jiffies = (stat.utime - info.utime) + (stat.stime - info.stime);
        const auto use = jiffies / sysconf(_SC_CLK_TCK) / (static_cast<double>((now - info.time) / 1ns) / 1e9);
        const auto first = info.time == decltype(info.time)(0s);
        info.utime = stat.utime;
        info.stime = stat.stime;
        info.time = now;
        if (!first) info.msg.usage = use;
        return true;
    }

    bool RegisterClient::send() {
        if (client->service_is_ready()) {
            client->async_send_request(request);
            return true;
        }
        return false;
    }
    void RegisterClient::init(const std::string &name, rclcpp::Node *node, std::chrono::duration<long> d) {
        if (node == nullptr) cv::error(cv::Error::StsNullPtr, "node == nullptr (" + name + ")", CV_Func, __FILE__, __LINE__);
        if (name.empty()) cv::error(cv::Error::StsAssert, "name is empty (" + std::string(node->get_name()) + ")", CV_Func, __FILE__, __LINE__);
        request = std::make_shared<SrvRegister::Request>();
        request->name = std::string(node->get_name()) + "/" + name;
        client = node->create_client<SrvRegister>("/ifr/watcher/cpu/register");
        timer = node->create_wall_timer(d, std::bind(&RegisterClient::send, this));
        update();
    }
    void RegisterClient::init(const std::string &name, rclcpp::Node::SharedPtr node, std::chrono::duration<long> d) {
        init(name, node.get(), d);
    }

}// namespace ifr_watcher::cpu

// Register node as a component
#include "rclcpp_components/register_node_macro.hpp"
RCLCPP_COMPONENTS_REGISTER_NODE(ifr_watcher::cpu::Watcher)