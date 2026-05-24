/// 版权所有: 北方工业大学 IFR 实验室 DreamTeam 战队感知组
/// Copyright: North China University of Technology IFR Laboratory DreamTeam Perception Group
/// 网站(Website): https://github.com/ifr-cv
/// 创建者(Creator): yuanlu <2573580691@qq.com>
#ifndef IFR_ROS2_RC24__PACKAGE_RC24_BALL_DETECT__INFERENCE__HPP
#define IFR_ROS2_RC24__PACKAGE_RC24_BALL_DETECT__INFERENCE__HPP

#include "rc24_ball_detect/common.hpp"
#include "rc24_ball_detect/time_watcher.hpp"
#include "rc24_ball_detect/worker.hpp"
#include <chrono>
#include <cstddef>
#include <filesystem>
#include <fstream>
#include <memory>
#include <opencv2/core/cvstd.hpp>
#include <opencv2/core/mat.hpp>
#include <random>
#include <rclcpp/logger.hpp>
#include <rclcpp/rclcpp.hpp>
#include <string>
#include <vector>

namespace rc24_ball_detect::yolo {

    struct Detection {
        int class_id{0};
        std::string className{};
        float confidence{0.0};
        cv::Rect box{};
        int time;
    };

    /// @brief 使用设备类型, 支持 CPU(OpenCV), GPU(OpenCV), TORCH(libtorch+gpu)
    class Device {
    public:
        enum Val : int {
            UNKNOWN = -1,
            CV_CPU,
            CV_GPU,
            TORCH_CPU,
            TORCH_GPU,
        };
        static constexpr const char *NAMES[] = {"CV_CPU", "CV_GPU", "TORCH_CPU", "TORCH_GPU"};
        static constexpr const size_t NUMS = sizeof(NAMES) / sizeof(NAMES[0]);
        std::string to_string() const {
            if (0 <= d_ && d_ < NUMS) return NAMES[d_];
            if (d_ == UNKNOWN) return "UNKNOWN " + raw_;
            return std::to_string(int(d_));
        }
        static Device from_string(std::string d) {
            d = cv::toUpperCase(d);
            for (size_t i = 0; i < NUMS; i++)
                if (d == NAMES[i]) return {Val(i), d};
            return {UNKNOWN, d};
        }
        [[nodiscard]] const Val &val() const { return d_; }
        [[nodiscard]] const std::string &raw() const { return raw_; }

        Device(Val d) : Device(std::move(d), "") {}
        inline operator Val() const { return d_; }
        inline operator std::string() const { return to_string(); }

    private:
        Val d_;
        std::string raw_;

        Device(Val d, std::string raw) : d_(std::move(d)), raw_(std::move(raw)) {}
    };


    /// @brief 推理
    class Inference {
        IFR_CLS_NCMC_P(Inference)
    public:
        using DetectWorker = util::Worker<cv::Mat, std::pair<cv::Mat, std::vector<Detection>>>;

        Inference(DetectWorker::FuncConsumer consumer,
                  rclcpp::Logger detect_logger,
                  rclcpp::Logger handler_logger,
                  const int thread = 7,
                  const int max_detect_size = 64,
                  const int max_handler_size = 64,
                  const std::chrono::steady_clock::duration &max_wait = std::chrono::milliseconds(100),
                  const cv::Size &model_input_shape = {640, 480},
                  const std::string &classes_file_path = "");

        DetectWorker::TaskIdx input(const cv::Mat &input);

        void wait();

        /// @brief 获取推理时间使用信息
        util::TimeUseInfo::SharedPtr getDetectTimeUseInfo() const { return tui_detect; }

    protected:
        static std::vector<std::string> loadClassesFromFile(const std::string &classes_file_path);

        virtual DetectWorker::Output detect(const DetectWorker::Input &input,
                                            const DetectWorker::ThreadIdx &thread_idx,
                                            const DetectWorker::TaskIdx &task_idx) = 0;

    protected:
        rclcpp::Logger detect_logger;
        DetectWorker::SeqCPtr consumer;
        DetectWorker::SharedPtr worker;
        const std::vector<std::string> classes;
        const cv::Size2f modelShape;


        float modelConfidenceThreshold{0.25};
        float modelScoreThreshold{0.45};
        float modelNMSThreshold{0.50};

        util::TimeUseInfo::SharedPtr tui_detect = std::make_shared<util::TimeUseInfo>();

    public:
        /// @brief 获取ros2接口的推理器
        /// @details 注册变量: model, classes, max_detect_size, max_handler_size, max_wait, thread_num, input.w, input.h
        /// @param is_realtime 是否是实时数据, 如果是则在达到性能瓶颈时丢弃旧数据, 否则会逐帧处理所有数据
        /// @param func 处理回调函数
        static std::unique_ptr<rc24_ball_detect::yolo::Inference> getInference(
                rclcpp::Node::SharedPtr node, bool is_realtime,
                yolo::Inference::DetectWorker::FuncConsumer func);
    };


}// namespace rc24_ball_detect::yolo
#endif// IFR_ROS2_RC24__PACKAGE_RC24_BALL_DETECT__INFERENCE__HPP
