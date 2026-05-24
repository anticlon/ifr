#include "rc24_ball_detect/inference/torch.hpp"
#include <c10/core/DeviceType.h>
#include <chrono>
#include <opencv2/imgproc.hpp>
#include <rclcpp/logging.hpp>

namespace rc24_ball_detect::yolo {

    InferenceTorch::InferenceTorch(DetectWorker::FuncConsumer consumer,
                                   const std::string &model_path,
                                   const bool use_cuda,
                                   rclcpp::Logger detect_logger,
                                   rclcpp::Logger handler_logger,
                                   const int thread,
                                   const int max_detect_size,
                                   const int max_handler_size,
                                   const std::chrono::steady_clock::duration &max_wait,
                                   const cv::Size &model_input_shape,
                                   const std::string &classesTxtFile)
        : Inference(consumer, detect_logger, handler_logger, thread, max_detect_size, max_handler_size, max_wait, model_input_shape, classesTxtFile),
          device(use_cuda ? torch::kCUDA : torch::kCPU) {
        if (use_cuda) IFR_ASSERT(torch::cuda::is_available(), "cuda is not available");
        for (int i = 0; i < thread; ++i) {
            nets.emplace_back(loadTorchScriptNetwork(model_path));
        }
    }
    std::pair<cv::Mat, std::vector<rc24_ball_detect::yolo::Detection>> InferenceTorch::detect(
            const cv::Mat &image,
            const DetectWorker::ThreadIdx &thread_idx,
            const DetectWorker::TaskIdx &task_idx) {
        using torch::indexing::None;
        using torch::indexing::Slice;
        util::TimeRecorder tr(tui_detect);
#define TIME(x) auto t##x = std::chrono::steady_clock::now();
        TIME(1)
        IFR_ASSERT(thread_idx < nets.size(), "Bad thread idx: " + std::to_string(thread_idx) + ", thread num: " + std::to_string(nets.size()));
        auto &net = nets[thread_idx];
        cv::Mat rgb;
        if (image.channels() == 1) {
            cv::cvtColor(image, rgb, cv::COLOR_BayerRG2RGB);
        } else {
            rgb = image;
        }
        TIME(2)
        cv::Mat input_image;
        auto s = letterbox(rgb, input_image, {640, 640});//640
        TIME(3)
        //RCLCPP_INFO_STREAM(this->detect_logger, "detect0: sz=" << input_image.size() <<", "<< (*net.parameters().begin()).device() << ", " << input_image.channels());
        torch::Tensor image_tensor = torch::from_blob(input_image.data, {input_image.rows, input_image.cols, 3}, torch::kByte).to(device);
        //RCLCPP_INFO_STREAM(this->detect_logger, "detect1: sz=" << input_image.size() <<", "<< (*net.parameters().begin()).device() << ", " << input_image.channels() << " type: " << input_image.type() << ", " << device);
        image_tensor = image_tensor.toType(torch::kFloat32).div(255);
        image_tensor = image_tensor.permute({2, 0, 1});
        image_tensor = image_tensor.unsqueeze(0).to(device);
        std::vector<torch::jit::IValue> inputs{image_tensor};

        TIME(4)
        // Inference
        //RCLCPP_INFO_STREAM(this->detect_logger, "detect2: sz=" << input_image.size()<<", "<<image_tensor.device()<<", "<< (*net.parameters().begin()).device() << ", " << input_image.channels());
        torch::Tensor output = net.forward(inputs).toTensor().cpu();
        // 执行推理
        // c10::IValue output = net.forward({image_tensor});
        // auto output_tuple = output.toTuple()->elements();

        // // 将TupleElements转换为std::vector<torch::Tensor>
        // std::vector<torch::Tensor> outputs;
        // for (const auto &elem : output_tuple) {
        //     outputs.push_back(elem.toTensor());
        // }
        //RCLCPP_INFO_STREAM(this->detect_logger, "detect3: sz=" << input_image.size()<<", "<<output.device()<<", "<< (*net.parameters().begin()).device() << ", " << input_image.channels());
        //RCLCPP_INFO_STREAM(this->detect_logger, "detect finish");

        TIME(5)
        //NMS
        // auto keep = non_max_suppression(output)[0];
        // auto boxes = keep.index({Slice(), Slice(None, 4)});
        // keep.index_put_({Slice(), Slice(None, 4)}, scale_boxes({input_image.rows, input_image.cols}, boxes, {image.rows, image.cols}));
        // std::vector<rc24_ball_detect::yolo::Detection> results;
        // results.resize(keep.size(0));
        // // 打印模型的原始输出
        // RCLCPP_INFO_STREAM(this->detect_logger, "Model output: " << output);

        // TIME(6)
        // for (int i = 0; i < keep.size(0); i++) {
        //     int x1 = keep[i][0].item().toFloat();
        //     int y1 = keep[i][1].item().toFloat();
        //     int x2 = keep[i][2].item().toFloat();
        //     int y2 = keep[i][3].item().toFloat();
        //     float conf = keep[i][4].item().toFloat();
        //     int cls = keep[i][5].item().toInt();
        //     if (conf > 1 || conf < 0.1) continue;
        //     auto &result = results[i];
        //     result.class_id = cls;
        //     RCLCPP_INFO_STREAM(detect_logger, "Class ID: " << cls);
        //     if (0 <= result.class_id && result.class_id < classes.size()) {
        //         result.className = classes[result.class_id];
        //     } else {
        //         RCLCPP_WARN_STREAM(detect_logger, "Bad clas ID: " << result.class_id);
        //         result.className = "???";
        //     }
        // //RCLCPP_INFO_STREAM(this->detect_logger, "detect idx = " << task_idx << ", i=" << i << ", xyxy = " << x1 << ", " << y1 << ", " << x2 << ", " << y2);
        //     result.confidence = conf;
        //     result.box.x = x1;
        //     result.box.y = y1;
        //     result.box.width = x2 - x1;
        //     result.box.height = y2 - y1;
        //     RCLCPP_INFO_STREAM(this->detect_logger, "confidence = " << result.confidence << " result.box.x = " << result.box.x << " result.box.y = " << result.box.x << " result.box.width = " << result.box.width << " result.box.height = " << result.box.height);
        // }

        auto boxes = output[0].index({Slice(), Slice(None, 4)});
        output[0].index_put_({Slice(), Slice(None, 4)}, scale_boxes({input_image.rows, input_image.cols}, boxes, {image.rows, image.cols}));
        std::vector<rc24_ball_detect::yolo::Detection> results;
        results.resize(output[0].size(0));

        TIME(6)
        for (int i = 0; i < output[0].size(0); i++) {
            int x1 = output[0][i][0].item().toFloat();
            int y1 = output[0][i][1].item().toFloat();
            int x2 = output[0][i][2].item().toFloat();
            int y2 = output[0][i][3].item().toFloat();
            float conf = output[0][i][4].item().toFloat();
            if (conf > 1 || conf < 0.5) continue;
            int cls = output[0][i][5].item().toInt();
            auto &result = results[i];
            result.class_id = cls;
            //RCLCPP_INFO_STREAM(detect_logger, "Class ID: " << cls);
            if (0 <= result.class_id && result.class_id < classes.size()) {
                result.className = classes[result.class_id];
            } else {
                RCLCPP_WARN_STREAM(detect_logger, "Bad clas ID: " << result.class_id);
                result.className = "???";
            }
            //RCLCPP_INFO_STREAM(this->detect_logger, "detect idx = "<< task_idx << ", i=" << i << ", xyxy = " << x1 << ", " << y1 << ", " << x2<<", "<<y2);

            result.confidence = conf;
            result.box.x = x1;
            result.box.y = y1;
            result.box.width = x2 - x1;
            result.box.height = y2 - y1;
            //RCLCPP_INFO_STREAM(this->detect_logger, "confidence = " << result.confidence << " result.box.x = " << result.box.x << " result.box.y = " << result.box.y << " result.box.width = " << result.box.width << " result.box.height = " << result.box.height);
        }
        TIME(7)
#undef TIME
#define Time(a, b) std::chrono::duration_cast<std::chrono::milliseconds>(t##a - t##b).count()
#define TIME(a, b) (", t" #b " ~ t" #a "=") << std::chrono::duration_cast<std::chrono::milliseconds>(t##a - t##b).count() << "ms"
        results[0].time = Time(7, 1);
        RCLCPP_INFO_STREAM(detect_logger,"all time:"<<TIME(7,1)<<" time:"<<TIME(2,1)<<TIME(3,2)<<TIME(4,3)<<TIME(5,4)<<TIME(6,5)<<TIME(7,6));

        // std::pair<cv::Mat, std::vector<rc24_ball_detect::yolo::Detection>>
        return {rgb, results};
    }

    torch::jit::script::Module InferenceTorch::loadTorchScriptNetwork(const std::string &model_path) {
        torch::jit::script::Module yolo_model;
        yolo_model = torch::jit::load(model_path);
        yolo_model.eval();
        yolo_model.to(device, torch::kFloat32);
        //RCLCPP_INFO_STREAM(detect_logger, "Model loaded to device: " << device);
        return yolo_model;
    }


    float InferenceTorch::generate_scale(const cv::Mat &image, const cv::Size2i &target_size) {
        const int &origin_w = image.cols;
        const int &origin_h = image.rows;

        const int &target_h = target_size.height;
        const int &target_w = target_size.width;

        const float ratio_h = static_cast<float>(target_h) / static_cast<float>(origin_h);
        const float ratio_w = static_cast<float>(target_w) / static_cast<float>(origin_w);
        const float resize_scale = std::min(ratio_h, ratio_w);
        return resize_scale;
    }

    float InferenceTorch::letterbox(const cv::Mat &input_image, cv::Mat &output_image, const cv::Size2i &target_size) {
        if (input_image.cols == target_size.width && input_image.rows == target_size.height) {
            if (input_image.data != output_image.data) {
                output_image = input_image.clone();
            }
            return 1.;
        }

        float resize_scale = generate_scale(input_image, target_size);
        int new_shape_w = std::round(input_image.cols * resize_scale);
        int new_shape_h = std::round(input_image.rows * resize_scale);
        float padw = (target_size.width - new_shape_w) / 2.;
        float padh = (target_size.height - new_shape_h) / 2.;

        int top = std::round(padh - 0.1);
        int bottom = std::round(padh + 0.1);
        int left = std::round(padw - 0.1);
        int right = std::round(padw + 0.1);

        cv::resize(input_image, output_image,
                   cv::Size(new_shape_w, new_shape_h),
                   0, 0, cv::INTER_AREA);

        cv::copyMakeBorder(output_image, output_image, top, bottom, left, right,
                           cv::BORDER_CONSTANT, cv::Scalar(114.));
        return resize_scale;
    }
    // Reference: https://github.com/pytorch/vision/blob/main/torchvision/csrc/ops/cpu/nms_kernel.cpp
    torch::Tensor InferenceTorch::nms(const torch::Tensor &bboxes, const torch::Tensor &scores, float iou_threshold) {
        if (bboxes.numel() == 0)
            return torch::empty({0}, bboxes.options().dtype(torch::kLong));

        auto x1_t = bboxes.select(1, 0).contiguous();
        auto y1_t = bboxes.select(1, 1).contiguous();
        auto x2_t = bboxes.select(1, 2).contiguous();
        auto y2_t = bboxes.select(1, 3).contiguous();

        torch::Tensor areas_t = (x2_t - x1_t) * (y2_t - y1_t);

        auto order_t = std::get<1>(
                scores.sort(/*stable=*/true, /*dim=*/0, /* descending=*/true));

        auto ndets = bboxes.size(0);
        torch::Tensor suppressed_t = torch::zeros({ndets}, bboxes.options().dtype(torch::kByte));
        torch::Tensor keep_t = torch::zeros({ndets}, bboxes.options().dtype(torch::kLong));

        auto suppressed = suppressed_t.data_ptr<uint8_t>();
        auto keep = keep_t.data_ptr<int64_t>();
        auto order = order_t.data_ptr<int64_t>();
        auto x1 = x1_t.data_ptr<float>();
        auto y1 = y1_t.data_ptr<float>();
        auto x2 = x2_t.data_ptr<float>();
        auto y2 = y2_t.data_ptr<float>();
        auto areas = areas_t.data_ptr<float>();

        int64_t num_to_keep = 0;

        for (int64_t _i = 0; _i < ndets; _i++) {
            auto i = order[_i];
            if (suppressed[i] == 1)
                continue;
            keep[num_to_keep++] = i;
            auto ix1 = x1[i];
            auto iy1 = y1[i];
            auto ix2 = x2[i];
            auto iy2 = y2[i];
            auto iarea = areas[i];

            for (int64_t _j = _i + 1; _j < ndets; _j++) {
                auto j = order[_j];
                if (suppressed[j] == 1)
                    continue;
                auto xx1 = std::max(ix1, x1[j]);
                auto yy1 = std::max(iy1, y1[j]);
                auto xx2 = std::min(ix2, x2[j]);
                auto yy2 = std::min(iy2, y2[j]);

                auto w = std::max(static_cast<float>(0), xx2 - xx1);
                auto h = std::max(static_cast<float>(0), yy2 - yy1);
                auto inter = w * h;
                auto ovr = inter / (iarea + areas[j] - inter);
                if (ovr > iou_threshold)
                    suppressed[j] = 1;
            }
        }
        return keep_t.narrow(0, 0, num_to_keep);
    }


    torch::Tensor InferenceTorch::xywh2xyxy(const torch::Tensor &x) {
        auto y = torch::empty_like(x);
        auto dw = x.index({"...", 2}).div(2);
        auto dh = x.index({"...", 3}).div(2);
        y.index_put_({"...", 0}, x.index({"...", 0}) - dw);
        y.index_put_({"...", 1}, x.index({"...", 1}) - dh);
        y.index_put_({"...", 2}, x.index({"...", 0}) + dw);
        y.index_put_({"...", 3}, x.index({"...", 1}) + dh);
        return y;
    }

    torch::Tensor InferenceTorch::non_max_suppression(torch::Tensor &prediction, float conf_thres, float iou_thres, int max_det) {
        using torch::indexing::None;
        using torch::indexing::Slice;
        auto bs = prediction.size(0);
        auto nc = prediction.size(1) - 4;
        auto nm = prediction.size(1) - nc - 4;
        auto mi = 4 + nc;
        auto xc = prediction.index({Slice(), Slice(4, mi)}).amax(1) > conf_thres;

        prediction = prediction.transpose(-1, -2);
        prediction.index_put_({"...", Slice({None, 4})}, xywh2xyxy(prediction.index({"...", Slice(None, 4)})));

        std::vector<torch::Tensor> output;
        for (int i = 0; i < bs; i++) {
            output.push_back(torch::zeros({0, 6 + nm}, prediction.device()));
        }

        for (int xi = 0; xi < prediction.size(0); xi++) {
            auto x = prediction[xi];
            x = x.index({xc[xi]});
            auto x_split = x.split({4, nc, nm}, 1);
            auto box = x_split[0], cls = x_split[1], mask = x_split[2];
            auto [conf, j] = cls.max(1, true);
            x = torch::cat({box, conf, j.toType(torch::kFloat), mask}, 1);
            x = x.index({conf.view(-1) > conf_thres});
            int n = x.size(0);
            if (!n) { continue; }

            // NMS
            auto c = x.index({Slice(), Slice{5, 6}}) * 7680;
            auto boxes = x.index({Slice(), Slice(None, 4)}) + c;
            auto scores = x.index({Slice(), 4});
            auto i = nms(boxes, scores, iou_thres);
            i = i.index({Slice(None, max_det)});
            output[xi] = x.index({i});
        }

        return torch::stack(output);
    }

    torch::Tensor InferenceTorch::scale_boxes(const std::vector<int> &img1_shape, torch::Tensor &boxes, const std::vector<int> &img0_shape) {
        using torch::indexing::None;
        using torch::indexing::Slice;
        auto gain = (std::min) ((float) img1_shape[0] / img0_shape[0], (float) img1_shape[1] / img0_shape[1]);
        auto pad0 = std::round((float) (img1_shape[1] - img0_shape[1] * gain) / 2. - 0.1);
        auto pad1 = std::round((float) (img1_shape[0] - img0_shape[0] * gain) / 2. - 0.1);

        boxes.index_put_({"...", 0}, boxes.index({"...", 0}) - pad0);
        boxes.index_put_({"...", 2}, boxes.index({"...", 2}) - pad0);
        boxes.index_put_({"...", 1}, boxes.index({"...", 1}) - pad1);
        boxes.index_put_({"...", 3}, boxes.index({"...", 3}) - pad1);
        boxes.index_put_({"...", Slice(None, 4)}, boxes.index({"...", Slice(None, 4)}).div(gain));
        return boxes;
    }


}// namespace rc24_ball_detect::yolo