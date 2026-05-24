/// 版权所有: 北方工业大学 IFR 实验室 DreamTeam 战队感知组
/// Copyright: North China University of Technology IFR Laboratory DreamTeam Perception Group
/// 网站(Website): https://github.com/ifr-cv
/// 创建者(Creator): yuanlu <2573580691@qq.com>
#include "rc24_ball_detect/nodes.hpp"
#include "rc24_ball_detect/color_detect.hpp"
#include "rc24_ball_detect/inference/inference.hpp"
#include <ament_index_cpp/get_package_share_directory.hpp>
#include <chrono>
#include <cv_bridge/cv_bridge.h>
#include <filesystem>
#include <ifr_common/crc.h>
#include <opencv2/core/types.hpp>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>
#include <rclcpp/logging.hpp>
#include <rclcpp/node.hpp>
#include <rclcpp/utilities.hpp>
#include <stdexcept>
#include <string>
#include "rc24_ball_detect/sort-C++/SORT.h"
namespace rc24_ball_detect {

    cv::Mat generateHistograms(cv::Mat mat, std::vector<rc24_ball_detect::yolo::Detection> &detections) {
        int histSize = 256;      // Number of bins
        float range[] = {0, 256};// H range from 0 to 255
        const float *histRange = {range};
        int hist_h = 400;// Histogram height
        int hist_w = 512;// Histogram width
        int bin_w = cvRound((double) hist_w / histSize);

        // Prepare vector to store all combined images
        std::vector<cv::Mat> combinedImages;

        for (const auto &detection: detections) {
            cv::Mat roi = mat(detection.box);
            // std::cout << detection.box << ", " << mat.empty() << ", " << roi.empty() << std::endl;
            cv::Mat hsv;
            cv::cvtColor(roi, hsv, cv::COLOR_BGR2HSV);
            cv::Mat roi_resize;
            cv::resize(roi, roi_resize, cv::Size{hist_w, hist_h});

            // Compute histogram of the H channel
            std::vector<cv::Mat> hsv_channels;
            cv::split(hsv, hsv_channels);
            cv::Mat h_channel = hsv_channels[0];
            cv::Mat hist;

            cv::calcHist(&h_channel, 1, 0, cv::Mat(), hist, 1, &histSize, &histRange, true, false);
            cv::normalize(hist, hist, 0, hist_h, cv::NORM_MINMAX, -1, cv::Mat());

            // Draw the histogram
            cv::Mat histImage(hist_h, hist_w, CV_8UC3, cv::Scalar(0, 0, 0));
            double maxVal = 0;
            int maxIdx = 0;
            cv::minMaxIdx(hist, nullptr, &maxVal, nullptr, &maxIdx);// Find the index of max histogram value
            for (int i = 1; i < histSize; i++) {
                cv::line(histImage, cv::Point(bin_w * (i - 1), hist_h - cvRound(hist.at<float>(i - 1))),
                         cv::Point(bin_w * (i), hist_h - cvRound(hist.at<float>(i))),
                         cv::Scalar(255, 255, 255), 3, cv::LINE_AA, 0);
            }
            std::string text = "Most frequent H: " + std::to_string(maxIdx);
            cv::putText(histImage, text, cv::Point(10, 30), cv::FONT_HERSHEY_SIMPLEX, 0.7, cv::Scalar(255, 255, 255), 2);


            // Create an image with both the ROI and the histogram
            cv::Mat combinedImage(roi_resize.rows + hist_h, std::max(roi_resize.cols, hist_w), CV_8UC3, cv::Scalar(0, 0, 0));
            roi_resize.copyTo(combinedImage(cv::Rect(0, 0, roi_resize.cols, roi_resize.rows)));
            histImage.copyTo(combinedImage(cv::Rect(0, roi_resize.rows, hist_w, hist_h)));

            combinedImages.push_back(combinedImage);
        }

        // Concatenate all combined images horizontally
        cv::Mat finalImage;
        cv::hconcat(combinedImages.data(), combinedImages.size(), finalImage);

        return finalImage;
    }

    NodeImg::NodeImg(const rclcpp::NodeOptions &opt)
        : rclcpp::Node("ball_detect_img", opt) {
        std::filesystem::path input_dir = this->declare_parameter("input_dir", "");
        std::filesystem::path output_dir = this->declare_parameter("output_dir", "");
        if (input_dir.empty() || output_dir.empty()) {
            RCLCPP_FATAL_STREAM(this->get_logger(), "\"input_dir\" or \"output_dir\" not specified!");
            throw std::runtime_error(this->get_name() + std::string{": bad param"});
        }

        RCLCPP_INFO_STREAM(this->get_logger(), "Input directory : " << input_dir);
        if (!std::filesystem::exists(input_dir) || !std::filesystem::is_directory(input_dir)) {
            RCLCPP_FATAL(this->get_logger(), "Input directory does not exist or is not a directory!");
            throw std::runtime_error(this->get_name() + std::string{": bad input_dir"});
        }

        RCLCPP_INFO_STREAM(this->get_logger(), "Output directory : " << output_dir);
        if (!std::filesystem::exists(output_dir) || !std::filesystem::is_directory(output_dir)) {
            RCLCPP_FATAL(this->get_logger(), "Output directory does not exist or is not a directory!");
            throw std::runtime_error(this->get_name() + std::string{": bad output_dir"});
        }

        struct FileInfo {
            std::filesystem::path in;
            std::filesystem::path out;
            cv::Mat mat;
        };
        std::vector<FileInfo> files;
        for (const auto &entry: std::filesystem::directory_iterator(input_dir)) {
            if (entry.is_regular_file()) {
                auto path = entry.path();
                auto img = cv::imread(entry.path());
                if (img.empty()) {
                    RCLCPP_ERROR_STREAM(this->get_logger(), "Failed read img: " << path);
                } else {
                    files.push_back({path, output_dir / path.filename(), img});
                }
            }
        }
        RCLCPP_INFO_STREAM(this->get_logger(), "Loaded " << files.size() << " img(s)");

        std::random_device rd;
        std::mt19937 gen(rd());
        auto yolo = yolo::Inference::getInference(this->create_sub_node("inference"), false, [this, &files, &gen](const yolo::Inference::DetectWorker::Output &data, const size_t &id) {
            auto mat = data.first.clone();
            auto detections = data.second;
            auto file = files[id];

            // auto result = generateHistograms(data.first, detections);
            std::uniform_int_distribution<int> dis(100, 255);
            for (const auto &detection: detections) {
                auto ball_color = ColorDetect::detect(this->create_sub_node("ColorDetect"), data.first, detection.box);
                auto className = ColorDetect::to_string(ColorDetect::detect(this->create_sub_node("ColorDetect"), data.first, detection.box));
                cv::Scalar color{ColorDetect::generateRandomColor(ball_color)};
                cv::rectangle(mat, detection.box, color, 2);
                std::string label = className + std::string{" "} + std::to_string(detection.confidence).substr(0, 4);
                int baseline;
                cv::Size label_size = cv::getTextSize(label, cv::FONT_HERSHEY_SIMPLEX, 0.5, 1, &baseline);
                cv::rectangle(mat, cv::Point(detection.box.x, detection.box.y - label_size.height - 10),
                              cv::Point(detection.box.x + label_size.width, detection.box.y), color, cv::FILLED);
                cv::putText(mat, label, cv::Point(detection.box.x, detection.box.y - 5), cv::FONT_HERSHEY_SIMPLEX, 0.5, cv::Scalar(255, 255, 255), 1);
            }
            cv::imwrite(file.out, mat);
            // cv::imwrite(file.out, result);
        });
        RCLCPP_INFO_STREAM(this->get_logger(), "Loaded model");

        for (const auto &file: files) {
            yolo->input(file.mat);
        }
        yolo->wait();
        RCLCPP_INFO_STREAM(this->get_logger(), "Finished");
        RCLCPP_INFO_STREAM(this->get_logger(), "Success detect! time = " << yolo->getDetectTimeUseInfo()->duration_total() << " ms");
        rclcpp::shutdown();
    }
    NodeVideo::NodeVideo(const rclcpp::NodeOptions &opt)
        : rclcpp::Node("ball_detect_video", opt) {
        std::filesystem::path input_file = this->declare_parameter("input", "");
        std::filesystem::path output_file = this->declare_parameter("output", "");
        if (input_file.empty() || output_file.empty()) {
            RCLCPP_FATAL_STREAM(this->get_logger(), "\"input_file\" or \"output_file\" not specified!");
            throw std::runtime_error(this->get_name() + std::string{": bad param"});
        }

        RCLCPP_INFO_STREAM(this->get_logger(), "Input video : " << input_file);
        if (!std::filesystem::exists(input_file) || !std::filesystem::is_regular_file(input_file)) {
            RCLCPP_FATAL(this->get_logger(), "Input video does not exist or is not a file!");
            throw std::runtime_error(this->get_name() + std::string{": bad input_file"});
        }

        RCLCPP_INFO_STREAM(this->get_logger(), "Output video : " << output_file);
        std::filesystem::create_directories(output_file.parent_path());

        // read video
        cv::VideoCapture video_in(input_file);
        if (!video_in.isOpened()) {
            RCLCPP_FATAL_STREAM(this->get_logger(), "Failed opening video stream or file: " << input_file);
            throw std::runtime_error(this->get_name() + std::string{": bad input_file"});
        }
        const auto frame_w = static_cast<int>(video_in.get(cv::CAP_PROP_FRAME_WIDTH));
        const auto frame_h = static_cast<int>(video_in.get(cv::CAP_PROP_FRAME_HEIGHT));
        const auto fps = video_in.get(cv::CAP_PROP_FPS);
        auto frame_count = static_cast<int>(video_in.get(cv::CAP_PROP_FRAME_COUNT));
        bool is_rt = false;// 实时数据
        if (frame_count < 0) {
            is_rt = true;
            auto rt_max_frame = this->declare_parameter("rt_max_frame", 100);
            RCLCPP_INFO_STREAM(this->get_logger(), "Unknown frame_count: " << frame_count << ", use rt_max_frame: " << rt_max_frame);
            frame_count = rt_max_frame;
        }
        RCLCPP_INFO(this->get_logger(), "input video info: frame = %d, w = %d, h = %d, rt = %s", frame_count, frame_w, frame_h, is_rt ? "True" : "False");


        // write video
        auto video_out_type = this->declare_parameter("video_out_type", "MP4V");
        if (video_out_type.size() != 4) {
            RCLCPP_FATAL_STREAM(this->get_logger(), "Bad video_out_type: \"" << video_out_type << "\", len: " << video_out_type.size() << " != 4" << input_file);
            throw std::runtime_error(this->get_name() + std::string{": bad video_out_type"});
        }
        auto fourcc = cv::VideoWriter::fourcc(
                video_out_type[0],
                video_out_type[1],
                video_out_type[2],
                video_out_type[3]);
        RCLCPP_INFO_STREAM(this->get_logger(), "Loading output video " << output_file << ", fourcc = " << video_out_type);
        auto video_out = std::make_shared<cv::VideoWriter>(
                output_file, fourcc, fps, cv::Size(frame_w, frame_h));
        if (!video_out->isOpened()) {
            RCLCPP_FATAL_STREAM(this->get_logger(), "Failed opening video stream or file: " << output_file);
            throw std::runtime_error(this->get_name() + std::string{": Failed opening video stream or file"});
        }

        std::random_device rd;
        std::mt19937 gen(rd());
        auto yolo = yolo::Inference::getInference(this->create_sub_node("inference"), false, [this, video_out, &gen](const yolo::Inference::DetectWorker::Output &data, const size_t &id) {
            auto mat = data.first.clone();
            auto detections = data.second;

            std::uniform_int_distribution<int> dis(100, 255);
            for (const auto &detection: detections) {
                auto ball_color = ColorDetect::detect(this->create_sub_node("ColorDetect"),data.first, detection.box);
                auto className = ColorDetect::to_string(ColorDetect::detect(this->create_sub_node("ColorDetect"),data.first, detection.box));
                cv::Scalar color{ColorDetect::generateRandomColor(ball_color)};
                cv::rectangle(mat, detection.box, color, 2);
                std::string label = className + std::string{" "} + std::to_string(detection.confidence).substr(0, 4);
                int baseline;
                cv::Size label_size = cv::getTextSize(label, cv::FONT_HERSHEY_SIMPLEX, 0.5, 1, &baseline);
                cv::rectangle(mat, cv::Point(detection.box.x, detection.box.y - label_size.height - 10),
                              cv::Point(detection.box.x + label_size.width, detection.box.y), color, cv::FILLED);
                cv::putText(mat, label, cv::Point(detection.box.x, detection.box.y - 5), cv::FONT_HERSHEY_SIMPLEX, 0.5, cv::Scalar(255, 255, 255), 1);
            }

            video_out->write(mat);
        });
        RCLCPP_INFO_STREAM(this->get_logger(), "Loaded model");

        int frame_cnt = 0;
        cv::Mat frame;
        while (video_in.read(frame)) {
            if (++frame_cnt > frame_count) break;
            RCLCPP_INFO_STREAM_THROTTLE(this->get_logger(), *this->get_clock(), 1e3, "Frame " << frame_cnt << "/" << frame_count);
            yolo->input(frame.clone());
        }
        yolo->wait();
        RCLCPP_INFO_STREAM(this->get_logger(), "Finished");
        RCLCPP_INFO_STREAM(this->get_logger(), "Success detect! time = " << yolo->getDetectTimeUseInfo()->duration_total() << " ms");
        rclcpp::shutdown();
    }
    NodeCamera::NodeCamera(const rclcpp::NodeOptions &opt)
        : rclcpp::Node("ball_detect", opt), serial_port(this) {

        sub_cam_info = this->create_subscription<sensor_msgs::msg::CameraInfo>(
                "/image_bayer/camera_info", rclcpp::SensorDataQoS(),
                [this](sensor_msgs::msg::CameraInfo::SharedPtr cam) {
                    RCLCPP_INFO(this->get_logger(), "Received camera infos");
                    cameraMatrix = cam->k;
                    distCoeffs = cam->d;
                    RCLCPP_INFO_STREAM(this->get_logger(), "cameraMatrix: " << cv::Matx33d(cameraMatrix.data()));
                    sub_cam_info.reset();

                });
        
        
        yolo = yolo::Inference::getInference(this->create_sub_node("inference"), true, [this](const yolo::Inference::DetectWorker::Output &data, const size_t &id) {
        // SwitchHeadReader ()
        // serial_port.load_read();
        //bool is_read = serial_port.readByte(reinterpret_cast<const uint8_t *>(&));//串口接收
        // if (is_read == true)
        //     RCLCPP_INFO_STREAM(this->get_logger(), "need_data.head: " << <>need_data.head << "need_data.need_colour: " << need_data.need_colour << "need_data.crc: " << need_data.crc);
        // else 
        // {
        //     RCLCPP_INFO_STREAM(this->get_logger(), "no read usart meessage");
        // }

            auto header = img_info.take(id);
            if (!header) {
                RCLCPP_WARN_STREAM(this->get_logger(), "Failed get task header: " << id);
                header = {};
            }
            auto mat = data.first.clone();
            auto detections = data.second;
            int time = detections[0].time;
            foxglove_msgs::msg::ImageMarkerArray ima;

            size_t marker_id = 0;
            balls_infos.clear();
            //RCLCPP_INFO_STREAM(this->get_logger(), "ball_const = " << detections.size());
            //RCLCPP_INFO_STREAM(this->get_logger(), "data.first.cols = " << data.first.cols << " data.first.rows = " << data.first.rows);
            vector<vector<SORT::TrackingBox>> detFrameData;
            vector<SORT::TrackingBox> trackingBoxes;
            SORT::SORT sort;
            for (const auto &detection: detections){
                const auto& [x,y,w,h] = detection.box;
                if (x <= 0 || y <= 0 || x > data.first.cols || y > data.first.rows || (w + x) < 0 || (w+x) > data.first.cols || (h + y) < 0 || (h + y) > data.first.rows) continue; 
                if (x >= 1770 || x <= 150 || (y + h / 2) <= 200 || (y + h / 2) >= 1150 || y > 1170)continue;
                trackingBoxes.emplace_back(detection.class_id, detection.box);
            }
            sort.handle(trackingBoxes);
            for (const auto &trackingBox: trackingBoxes) {
                // const auto& [x,y,w,h] = detection.box;
                // if (x <= 0 || y <= 0 || x > data.first.cols || y > data.first.rows || (w + x) < 0 || (w+x) > data.first.cols || (h + y) < 0 || (h + y) > data.first.rows) continue; 
                // if (x >= 1700 || x <= 150)continue;
                //RCLCPP_INFO_STREAM(this->get_logger(), "detect result: " << id << ", " << data.second.size() << "detect: sz=" << data.first.size() << ", data.first.channels = " << data.first.channels()<<", roi = "<< detection.box);
                auto ball_color = ColorDetect::detect(this->create_sub_node("ColorDetect"), data.first, trackingBox.box);
                auto className = ColorDetect::to_string(ball_color);
                RCLCPP_INFO_STREAM(this->get_logger(), "ball_color = " << className << ",w=" << trackingBox.box.width);
                if (static_cast<int>(ball_color) == 0) {//need_data.need_colour static_cast<int>(ball_color) == 0 || 
                    ColorDetect::Infos ball;
                    ball.id = marker_id;
                    ball.rect = trackingBox.box;
                    ball.color = ball_color;
                    balls_infos.push_back(ball);
                }
                //cv::Scalar color{ColorDetect::generateRandomColor(ball_color)};
                cv::Scalar color{94, 120, 255};
                ima = draw_box(ima, color, mat, detections[marker_id], className, marker_id);
                marker_id++;
            }
            
            // for (const auto&trackingBox: trackingBoxes){
            //     cv::Scalar color{94, 120, 255};
            //     ima = draw_box(ima, color, mat, detection, className, marker_id);
            //     marker_id++;
                
            // }
            if (!balls_infos.empty()) {
                int maxIndex = select_ball(balls_infos, 0.08);
                RCLCPP_INFO_STREAM(this->get_logger(), "balls.size =" << balls_infos.size() << " color = " << ColorDetect::to_string(balls_infos[maxIndex].color) << " balls[maxIndex].x = " << balls_infos[maxIndex].rect.x << " balls[maxIndex].w = " \
                << balls_infos[maxIndex].rect.width << " balls[maxIndex].y = " << balls_infos[maxIndex].rect.y << " balls[maxIndex].h = " << balls_infos[maxIndex].rect.height << " img_width = " << img_width << ", " << cameraMatrix[0] );
                
                double yaw = 2 * std::atan(img_width / (2 * cameraMatrix[0])) * (balls_infos[maxIndex].rect.x + balls_infos[maxIndex].rect.width / 2 - img_width / 2) / img_width;
                // cv::Mat point_img = (cv::Mat_<double>(2, 1) << balls[maxIndex].x + balls[maxIndex].w / 2, balls[maxIndex].y + balls[maxIndex].h / 2);

                // std::vector<cv::Point2f> undistortedPoints;
                // // cv::undistortPoints(point_img, undistortedPoints, cameraMatrix, distCoeffs);//去畸变
                // cv::Mat point_cam = K_inv * point_img;

                // 计算yaw
                // double X = point_img.at<double>(0, 0);
                // double Y = point_img.at<double>(1, 0);
                // double Z = point_img.at<double>(2, 0);
                // double yaw = std::atan2(X, Z);
                double yaw_angle = yaw * 180.0 / M_PI;
                // RCLCPP_INFO(this->get_logger(), "X = %lf", X);
                // RCLCPP_INFO(this->get_logger(), "Z = %lf", Z);
                //RCLCPP_INFO_STREAM(this->get_logger(), "yaw = " << yaw << "弧度" << "yaw_angle = " << yaw_angle << "度");
                if (time < 100)
                    set_ball_data.set(yaw_angle, (balls_infos[maxIndex].rect.y + balls_infos[maxIndex].rect.height / 2), true);
                else 
                    set_ball_data.set(yaw_angle / 2, (balls_infos[maxIndex].rect.y + balls_infos[maxIndex].rect.height / 2), true);
                if (static_cast<int>(balls_infos[maxIndex].color) == 0){
                    cv::Scalar color{255, 0, 0};
                    ima = draw_box(ima, color, mat, detections[balls_infos[maxIndex].id], ColorDetect::to_string(balls_infos[maxIndex].color), marker_id);
                }
                else {
                    cv::Scalar color{0, 0, 255};
                    ima = draw_box(ima, color, mat, detections[balls_infos[maxIndex].id], ColorDetect::to_string(balls_infos[maxIndex].color), marker_id);
                }
                RCLCPP_INFO(this->get_logger(), "ball_place info: head = %d, has_target = %d, yaw = %lf度, y_place = %d, crc = %d", set_ball_data.head, set_ball_data.has_target, set_ball_data.yaw / 100.0, set_ball_data.y_place, set_ball_data.crc);

            } else {
                RCLCPP_INFO(this->get_logger(), "No target");
                set_ball_data.set(0, 0, false);
            }
            if (serial_port.writeData(set_ball_data)){//发送
                std::exit(EXIT_FAILURE);
            }
            //RCLCPP_INFO_STREAM(this->get_logger(), "Success detect! time = " << yolo->getDetectTimeUseInfo()->duration_avg() << " ms");
            sensor_msgs::msg::Image::SharedPtr img_raw = cv_bridge::CvImage(*header, "bgr8", data.first).toImageMsg();
            sensor_msgs::msg::Image::SharedPtr img_detct = cv_bridge::CvImage(*header, "bgr8", mat).toImageMsg();
            pub_raw_img->publish(*img_raw);
            pub_detect_img->publish(*img_detct);
            pub_detect_marker->publish(ima);
            
        });


        sub_img = this->create_subscription<ifr_interface::msg::BayerImage>(
                "/image_bayer/image", rclcpp::SensorDataQoS(),
                std::bind(&NodeCamera::image_input, this, std::placeholders::_1));

        pub_img_back = this->create_publisher<ifr_interface::msg::CommonPtr>("image_bayer/return_ptr", 10);
        pub_raw_img = this->create_publisher<sensor_msgs::msg::Image>("/rc24_ball/img/raw", 10);
        pub_detect_img = this->create_publisher<sensor_msgs::msg::Image>("/rc24_ball/img/detect", 10);
        pub_detect_marker = this->create_publisher<foxglove_msgs::msg::ImageMarkerArray>("/rc24_ball/marker/detect", 10);
        RCLCPP_INFO_STREAM(this->get_logger(), "Successful init "<<this->get_name());
    }
    void NodeCamera::image_input(const ifr_interface::msg::BayerImage::SharedPtr msg) {
        auto idx = yolo->input(cv::Mat(msg->height, msg->width, CV_8UC1, reinterpret_cast<void *>(msg->data)));
        
        //RCLCPP_INFO_STREAM(this->get_logger(), "Loaded model");
        img_width = msg->width;
        img_info.add(idx, msg->header);
        pub_img_back->publish(ifr_interface::msg::CommonPtr{}.set__ptr(msg->data));
    }

    int NodeCamera::select_ball(const std::vector<ColorDetect::Infos>& balls, double tolerance){
        auto compareByWidth = [](const struct ColorDetect::Infos &a, const struct ColorDetect::Infos &b) {
                            return a.rect.width < b.rect.width;
        };
        // 带有容忍度的函数来找到宽度最大的矩形的索引
        auto maxElementIter = std::max_element(balls.begin(), balls.end(), compareByWidth);
        int maxIndex = std::distance(balls.begin(), maxElementIter);
        int n = balls.size();

        for (int i = 0; i < n; ++i) {
            if (i != maxIndex && std::abs(balls[i].rect.width - balls[maxIndex].rect.width) <= balls[maxIndex].rect.width * tolerance) {
                // 如果有两个宽度非常接近的矩形，选择离屏幕中心最近的
                if (abs(balls[i].rect.x - img_width / 2) < abs(balls[maxIndex].rect.x - img_width / 2)) {
                    maxIndex = i;
                    break;
                }
            }
        }
        return maxIndex;
    }
    foxglove_msgs::msg::ImageMarkerArray NodeCamera::draw_box(foxglove_msgs::msg::ImageMarkerArray ima, cv::Scalar color, cv::Mat mat, const rc24_ball_detect::yolo::Detection detection, 
    const char * className, size_t marker_id){
        cv::rectangle(mat, detection.box, color, 2);
        std::string label = className + std::string{" "} + std::to_string(detection.confidence).substr(0, 4);
        int baseline;
        cv::Size label_size = cv::getTextSize(label, cv::FONT_HERSHEY_SIMPLEX, 0.5, 1, &baseline);  
        cv::rectangle(mat, cv::Point(detection.box.x, detection.box.y - label_size.height - 10),
                        cv::Point(detection.box.x + label_size.width, detection.box.y), color, cv::FILLED);
        cv::putText(mat, label, cv::Point(detection.box.x, detection.box.y - 5), cv::FONT_HERSHEY_SIMPLEX, 0.5, cv::Scalar(255, 255, 255), 1);

        {
            visualization_msgs::msg::ImageMarker marker;
            marker.id = ++marker_id;
            marker.ns = "box";
            marker.type = visualization_msgs::msg::ImageMarker::LINE_LIST;
            marker.action = visualization_msgs::msg::ImageMarker::ADD;
            marker.lifetime = rclcpp::Duration::from_seconds(0.5);
            static constexpr const int n = 4;
            geometry_msgs::msg::Point pts[n];
            pts[0].set__x(detection.box.x).set__y(detection.box.y);
            pts[1].set__x(detection.box.x).set__y(detection.box.y + detection.box.height);
            pts[2].set__x(detection.box.x + detection.box.width).set__y(detection.box.y + detection.box.height);
            pts[3].set__x(detection.box.x + detection.box.width).set__y(detection.box.y);
            std_msgs::msg::ColorRGBA rgba;
            rgba.a = 1.0;
            rgba.r = color[0] / 255.0;
            rgba.g = color[1] / 255.0;
            rgba.b = color[2] / 255.0;
            for (int i = 0; i < n; ++i) {
                marker.points.emplace_back(pts[i]);
                marker.points.emplace_back(pts[(i + 1) % n]);
                marker.outline_colors.emplace_back(rgba);
            }
            ima.markers.emplace_back(marker);
        }
        return ima;
    }

}// namespace rc24_ball_detect

// Register node as a component
#include "rclcpp_components/register_node_macro.hpp"
RCLCPP_COMPONENTS_REGISTER_NODE(rc24_ball_detect::NodeImg)
RCLCPP_COMPONENTS_REGISTER_NODE(rc24_ball_detect::NodeVideo)
RCLCPP_COMPONENTS_REGISTER_NODE(rc24_ball_detect::NodeCamera)