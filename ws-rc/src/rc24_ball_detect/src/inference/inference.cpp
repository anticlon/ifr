/// 版权所有: 北方工业大学 IFR 实验室 DreamTeam 战队感知组
/// Copyright: North China University of Technology IFR Laboratory DreamTeam Perception Group
/// 网站(Website): https://github.com/ifr-cv
/// 创建者(Creator): yuanlu <2573580691@qq.com>
#include "rc24_ball_detect/inference/inference.hpp"
#include "rc24_ball_detect/inference/cv.hpp"
#include "rc24_ball_detect/inference/torch.hpp"
#include "rc24_ball_detect/time_watcher.hpp"
#include "spdlog/spdlog.h"
#include <ament_index_cpp/get_package_share_directory.hpp>
#include <cassert>
#include <chrono>
#include <filesystem>
#include <memory>
#include <opencv2/dnn/dnn.hpp>
#include <opencv2/imgproc.hpp>
#include <rclcpp/logging.hpp>
#include <stdexcept>
#include <utility>
namespace rc24_ball_detect::yolo {

    Inference::Inference(DetectWorker::FuncConsumer consumer,
                         rclcpp::Logger detect_logger,
                         rclcpp::Logger handler_logger,
                         const int thread,
                         const int max_detect_size,
                         const int max_handler_size,
                         const std::chrono::steady_clock::duration &max_wait,
                         const cv::Size &model_input_shape,
                         const std::string &classesTxtFile)
        : detect_logger(detect_logger),
          consumer(std::make_shared<DetectWorker::SeqC>(consumer, max_wait, handler_logger, max_handler_size)),
          worker(std::make_shared<DetectWorker>(
                  std::bind(&Inference::detect, this, std::placeholders::_1, std::placeholders::_2, std::placeholders::_3),
                  this->consumer, detect_logger, max_detect_size, thread)),
          classes(loadClassesFromFile(classesTxtFile)),
          modelShape(model_input_shape) {}

    Inference::DetectWorker::TaskIdx Inference::input(const cv::Mat &input) {
        return worker->addTask(input);
    }
    void Inference::wait() {
        worker->wait();
        consumer->wait();
    }


    std::vector<std::string> Inference::loadClassesFromFile(const std::string &classes_file_path) {
        if (!classes_file_path.empty()) {
            std::ifstream file(classes_file_path);
            if (file.is_open()) {
                std::string line;
                std::vector<std::string> classes;
                while (std::getline(file, line)) classes.push_back(line);
                return classes;
            }
        }
        return {"person", "bicycle", "car", "motorcycle", "airplane", "bus", "train", "truck", "boat", "traffic light", "fire hydrant", "stop sign", "parking meter", "bench", "bird", "cat", "dog", "horse", "sheep", "cow", "elephant", "bear", "zebra", "giraffe", "backpack", "umbrella", "handbag", "tie", "suitcase", "frisbee", "skis", "snowboard", "sports ball", "kite", "baseball bat", "baseball glove", "skateboard", "surfboard", "tennis racket", "bottle", "wine glass", "cup", "fork", "knife", "spoon", "bowl", "banana", "apple", "sandwich", "orange", "broccoli", "carrot", "hot dog", "pizza", "donut", "cake", "chair", "couch", "potted plant", "bed", "dining table", "toilet", "tv", "laptop", "mouse", "remote", "keyboard", "cell phone", "microwave", "oven", "toaster", "sink", "refrigerator", "book", "clock", "vase", "scissors", "teddy bear", "hair drier", "toothbrush"};
    }
    std::unique_ptr<rc24_ball_detect::yolo::Inference> Inference::getInference(rclcpp::Node::SharedPtr node, bool is_realtime,
                                                                               yolo::Inference::DetectWorker::FuncConsumer func) {
        auto inference_logger = node->get_logger();
        /// LOG GET, 创建新变量, 并打印日志
#define Value(val, expr) \
    auto val = expr;     \
    RCLCPP_INFO_STREAM(inference_logger, #val ": " << val)

        Value(model_dir, std::filesystem::path{ament_index_cpp::get_package_share_directory("rc24_ball_detect")} / "model");
        Value(model, model_dir / node->declare_parameter("model", "ballv10.2.torchscript", rcl_interfaces::msg::ParameterDescriptor{}.set__description("Model File, e.g. ballv10.2.torchscript").set__read_only(true), true));
        Value(model_class, model_dir / node->declare_parameter("classes", "ball.classes.txt", rcl_interfaces::msg::ParameterDescriptor{}.set__description("Model Class Name File, e.g. ball.classes.txt").set__read_only(true), true));
        Value(max_detect_size, is_realtime ? node->declare_parameter("max_detect_size", 64, rcl_interfaces::msg::ParameterDescriptor{}.set__description("detect buffer size, discard if exceeded").set__read_only(true), true) : -1);
        Value(max_handler_size, is_realtime ? node->declare_parameter("max_handler_size", 64, rcl_interfaces::msg::ParameterDescriptor{}.set__description("handler buffer size, discard if exceeded").set__read_only(true), true) : -1);
        Value(max_wait, is_realtime ? node->declare_parameter("max_wait", 100, rcl_interfaces::msg::ParameterDescriptor{}.set__description("work result sequence wait max time, ms").set__read_only(true), true) : 0);
        Value(thread_num, node->declare_parameter("thread_num", 4, rcl_interfaces::msg::ParameterDescriptor{}.set__description("worker thread").set__read_only(true), true));
        Value(input_w, node->declare_parameter("input.w", 640, rcl_interfaces::msg::ParameterDescriptor{}.set__description("input shape width").set__read_only(true), true));
        Value(input_h, node->declare_parameter("input.h", 480, rcl_interfaces::msg::ParameterDescriptor{}.set__description("input shape height").set__read_only(true), true));
        Value(device, Device::from_string(node->declare_parameter("device", "TORCH_GPU", rcl_interfaces::msg::ParameterDescriptor{}.set__description("cpu/gpu/torch").set__read_only(true), true)));
#undef Value
        cv::Size shape(input_w, input_h);
        RCLCPP_INFO_STREAM(inference_logger, "model: " << model);
        RCLCPP_INFO_STREAM(inference_logger, "device: " << device << ", shape: " << shape << ", thread: " << thread_num << ", rt: " << (is_realtime ? "True" : "False")//
                                                        << ", mds: " << max_detect_size << ", mhs: " << max_handler_size << ", mw: " << max_wait << "ms");
        if (!std::filesystem::exists(model)) {
            RCLCPP_ERROR_STREAM(inference_logger, "Not Found model: " << model);
            throw std::runtime_error(node->get_name() + std::string{": Not Found Model"});
        }
        auto detect_logger = inference_logger.get_child("detect");
        auto handler_logger = inference_logger.get_child("handler");
        RCLCPP_ERROR_STREAM(inference_logger, "device: " << device);
        switch (device) {
            case Device::CV_CPU:
            case Device::CV_GPU:
                return std::make_unique<yolo::InferenceCV>(func, model, device == Device::CV_GPU, detect_logger, handler_logger,
                                                           thread_num, max_detect_size, max_handler_size, std::chrono::milliseconds(max_wait),
                                                           shape, model_class);
            case Device::TORCH_CPU:
            case Device::TORCH_GPU:
                return std::make_unique<yolo::InferenceTorch>(func, model, device == Device::TORCH_GPU, detect_logger, handler_logger,
                                                              thread_num, max_detect_size, max_handler_size, std::chrono::milliseconds(max_wait),
                                                              shape, model_class);
            case Device::UNKNOWN:
            default:
                throw std::runtime_error(node->get_name() + std::string{": UNKNOWN DEVICE: "} + device.raw());
        }
    }
}// namespace rc24_ball_detect::yolo
