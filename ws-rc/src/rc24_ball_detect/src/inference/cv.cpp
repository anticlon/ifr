#include "rc24_ball_detect/inference/cv.hpp"
#include <rclcpp/logging.hpp>
namespace rc24_ball_detect::yolo {

    InferenceCV::InferenceCV(DetectWorker::FuncConsumer consumer,
                             const std::string &model_path,
                             bool use_cuda,
                             rclcpp::Logger detect_logger,
                             rclcpp::Logger handler_logger,
                             const int thread,
                             const int max_detect_size,
                             const int max_handler_size,
                             const std::chrono::steady_clock::duration &max_wait,
                             const cv::Size &model_input_shape,
                             const std::string &classesTxtFile)
        : Inference(consumer, detect_logger, handler_logger, thread, max_detect_size, max_handler_size, max_wait, model_input_shape, classesTxtFile) {
        for (int i = 0; i < thread; ++i) {
            nets.emplace_back(loadOnnxNetwork(model_path, use_cuda));
        }
    }
    std::pair<cv::Mat, std::vector<rc24_ball_detect::yolo::Detection>> InferenceCV::detect(
            const cv::Mat &input,
            const DetectWorker::ThreadIdx &thread_idx,
            const DetectWorker::TaskIdx &task_idx) {
        util::TimeRecorder tr(tui_detect);
        assert(thread_idx < nets.size());
        auto &net = nets[thread_idx];

        cv::Mat rgb;
        if (input.channels() == 1) {
            cv::cvtColor(input, rgb, cv::COLOR_BayerRG2RGB);
        } else {
            rgb = input;
        }

        cv::Mat modelInput = rgb;
        if (letterBoxForSquare && modelShape.width == modelShape.height)
            modelInput = formatToSquare(modelInput);

        cv::Mat blob;
        cv::dnn::blobFromImage(modelInput, blob, 1.0 / 255.0, modelShape, cv::Scalar(), true, false);
        net.setInput(blob);

        std::vector<cv::Mat> outputs;
        net.forward(outputs, net.getUnconnectedOutLayersNames());

        int rows = outputs[0].size[1];
        int dimensions = outputs[0].size[2];

        bool yolov8 = false;
        // yolov5 has an output of shape (batchSize, 25200, 85) (Num classes + box[x,y,w,h] + confidence[c])
        // yolov8 has an output of shape (batchSize, 84,  8400) (Num classes + box[x,y,w,h])
        if (dimensions > rows)// Check if the shape[2] is more than shape[1] (yolov8)
        {
            yolov8 = true;
            rows = outputs[0].size[2];
            dimensions = outputs[0].size[1];

            outputs[0] = outputs[0].reshape(1, dimensions);
            cv::transpose(outputs[0], outputs[0]);
        }
        float *data = (float *) outputs[0].data;

        float x_factor = modelInput.cols / modelShape.width;
        float y_factor = modelInput.rows / modelShape.height;

        std::vector<int> class_ids;
        std::vector<float> confidences;
        std::vector<cv::Rect> boxes;

        for (int i = 0; i < rows; ++i) {
            if (yolov8) {
                float *classes_scores = data + 4;

                cv::Mat scores(1, classes.size(), CV_32FC1, classes_scores);
                cv::Point class_id;
                double maxClassScore;

                minMaxLoc(scores, 0, &maxClassScore, 0, &class_id);

                if (maxClassScore > modelScoreThreshold) {
                    confidences.push_back(maxClassScore);
                    class_ids.push_back(class_id.x);

                    float x = data[0];
                    float y = data[1];
                    float w = data[2];
                    float h = data[3];

                    int left = int((x - 0.5 * w) * x_factor);
                    int top = int((y - 0.5 * h) * y_factor);

                    int width = int(w * x_factor);
                    int height = int(h * y_factor);
                    if (width * height <= 0) {
                        RCLCPP_WARN(detect_logger, "Result size is empty: xywh=%.2f,%.2f,%.2f,%.2f, thread=%ld, task=%ld, idx=%d",
                                    x, y, w, h, thread_idx, task_idx, i);
                    } else {
                        boxes.push_back(cv::Rect(left, top, width, height));
                    }
                }
            } else// yolov5
            {
                float confidence = data[4];

                if (confidence >= modelConfidenceThreshold) {
                    float *classes_scores = data + 5;

                    cv::Mat scores(1, classes.size(), CV_32FC1, classes_scores);
                    cv::Point class_id;
                    double max_class_score;

                    minMaxLoc(scores, 0, &max_class_score, 0, &class_id);

                    if (max_class_score > modelScoreThreshold) {
                        confidences.push_back(confidence);
                        class_ids.push_back(class_id.x);

                        float x = data[0];
                        float y = data[1];
                        float w = data[2];
                        float h = data[3];

                        int left = int((x - 0.5 * w) * x_factor);
                        int top = int((y - 0.5 * h) * y_factor);

                        int width = int(w * x_factor);
                        int height = int(h * y_factor);

                        boxes.push_back(cv::Rect(left, top, width, height));
                    }
                }
            }

            data += dimensions;
        }

        std::vector<int> nms_result;
        cv::dnn::NMSBoxes(boxes, confidences, modelScoreThreshold, modelNMSThreshold, nms_result);

        std::vector<Detection> detections{};
        for (unsigned long i = 0; i < nms_result.size(); ++i) {
            int idx = nms_result[i];

            Detection result;
            result.class_id = class_ids[idx];
            result.confidence = confidences[idx];

            if (0 <= result.class_id && result.class_id < classes.size()) {
                result.className = classes[result.class_id];
            } else {
                RCLCPP_WARN_STREAM(detect_logger, "Bad clas ID: " << result.class_id);
                result.className = "???";
            }
            result.box = boxes[idx];

            detections.push_back(result);
        }

        return std::make_pair(rgb, detections);
    }

    cv::dnn::Net InferenceCV::loadOnnxNetwork(const std::string &model_path, bool use_cuda) {
        auto net = cv::dnn::readNetFromONNX(model_path);
        if (use_cuda) {
            net.setPreferableBackend(cv::dnn::DNN_BACKEND_CUDA);
            net.setPreferableTarget(cv::dnn::DNN_TARGET_CUDA);
        } else {
            net.setPreferableBackend(cv::dnn::DNN_BACKEND_OPENCV);
            net.setPreferableTarget(cv::dnn::DNN_TARGET_CPU);
        }
        return net;
    }

    cv::Mat InferenceCV::formatToSquare(const cv::Mat &source) {
        int col = source.cols;
        int row = source.rows;
        int _max = MAX(col, row);
        cv::Mat result = cv::Mat::zeros(_max, _max, CV_8UC3);
        source.copyTo(result(cv::Rect(0, 0, col, row)));
        return result;
    }

}// namespace rc24_ball_detect::yolo