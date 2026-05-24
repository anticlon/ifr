#ifndef inf_cv
#define inf_cv
#include "rc24_ball_detect/common.hpp"
#include "rc24_ball_detect/inference/inference.hpp"
#include "rc24_ball_detect/time_watcher.hpp"
#include "rc24_ball_detect/worker.hpp"
#include <chrono>
#include <cstddef>
#include <filesystem>
#include <fstream>
#include <memory>
#include <opencv2/core/cvstd.hpp>
#include <opencv2/dnn.hpp>
#include <opencv2/imgproc.hpp>
#include <opencv2/opencv.hpp>
#include <random>
#include <rclcpp/logger.hpp>
#include <rclcpp/rclcpp.hpp>
#include <string>
#include <vector>
namespace rc24_ball_detect::yolo {


    /// @brief 推理
    class InferenceCV : public Inference {
        IFR_CLS_NCMC_P(InferenceCV)
    public:
        InferenceCV(DetectWorker::FuncConsumer consumer,
                    const std::string &model_path,
                    bool use_cuda,
                    rclcpp::Logger detect_logger,
                    rclcpp::Logger handler_logger,
                    const int thread = 7,
                    const int max_detect_size = 64,
                    const int max_handler_size = 64,
                    const std::chrono::steady_clock::duration &max_wait = std::chrono::milliseconds(100),
                    const cv::Size &model_input_shape = {640, 480},
                    const std::string &classes_file_path = "");

    private:
        static cv::dnn::Net loadOnnxNetwork(const std::string &model_path, bool use_cuda);
        cv::Mat formatToSquare(const cv::Mat &source);

        DetectWorker::Output detect(const DetectWorker::Input &input,
                                    const DetectWorker::ThreadIdx &thread_idx,
                                    const DetectWorker::TaskIdx &task_idx);

    private:
        std::vector<cv::dnn::Net> nets;
        bool letterBoxForSquare = true;
    };
}// namespace rc24_ball_detect::yolo
#endif