#ifndef inf_torch
#define inf_torch
#include "rc24_ball_detect/inference/inference.hpp"
#include <torch/script.h>
#include <torch/torch.h>
namespace rc24_ball_detect::yolo {


    /// @brief 推理
    class InferenceTorch : public Inference {
        IFR_CLS_NCMC_P(InferenceTorch)
    public:
        InferenceTorch(DetectWorker::FuncConsumer consumer,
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
        torch::jit::script::Module loadTorchScriptNetwork(const std::string &model_path);
        cv::Mat formatToSquare(const cv::Mat &source);

        DetectWorker::Output detect(const DetectWorker::Input &input,
                                    const DetectWorker::ThreadIdx &thread_idx,
                                    const DetectWorker::TaskIdx &task_idx);

    private:
        std::vector<torch::jit::script::Module> nets;
        const torch::Device device;
        bool letterBoxForSquare = true;

        float generate_scale(const cv::Mat &image, const cv::Size2i &target_size);
        float letterbox(const cv::Mat &input_image, cv::Mat &output_image, const cv::Size2i &target_size);
        torch::Tensor non_max_suppression(torch::Tensor &prediction, float conf_thres = 0.25, float iou_thres = 0.45, int max_det = 300);
        torch::Tensor xywh2xyxy(const torch::Tensor &x);
        torch::Tensor nms(const torch::Tensor &bboxes, const torch::Tensor &scores, float iou_threshold);
        torch::Tensor scale_boxes(const std::vector<int> &img1_shape, torch::Tensor &boxes, const std::vector<int> &img0_shape);
    };
}// namespace rc24_ball_detect::yolo
#endif