#include "fake_camera/node.hpp"
#include <chrono>
#include <filesystem>
#include <image_transport/image_transport.hpp>
#include <rclcpp/logging.hpp>
#include <rclcpp/node.hpp>
#include <rclcpp/utilities.hpp>
#include <sensor_msgs/image_encodings.hpp>
#include <sstream>

namespace {
    template<typename T>
    T declare_param(rclcpp::Node *node, const std::string &name, const T &val, std::string description = "") {
        rcl_interfaces::msg::ParameterDescriptor desc;
        if (!description.empty()) desc.description = description;
        return node->declare_parameter<T>(name, val, desc);
    }

    class TimeRecord {
    private:
        std::chrono::high_resolution_clock::time_point point;

    public:
        uint64_t time_;
        uint64_t count_;
        TimeRecord() : time_(0), count_(0) {}
        inline void start() {
            point = std::chrono::high_resolution_clock::now();
        }
        inline void stop() {
            auto now = std::chrono::high_resolution_clock::now();
            time_ += std::chrono::duration_cast<std::chrono::milliseconds>(now - point).count();
            count_++;
        }
        std::string info() const {
            std::ostringstream oss;
            oss << "(Avg: " << (double(time_) / count_) << "ms, Cnt: " << count_ << ")";
            return oss.str();
        }
        double cps() const {
            return (double(count_) / (double(time_) / 1000.0));
        }
    };
}// namespace

namespace fake_camera {
#define AV_ERROR(title, code)                                                                   \
    do {                                                                                        \
        std::string err(AV_ERROR_MAX_STRING_SIZE, '\0');                                        \
        av_strerror(code, err.data(), AV_ERROR_MAX_STRING_SIZE);                                \
        RCLCPP_ERROR_STREAM(this->get_logger(), title << err << " (line: " << __LINE__ << ")"); \
    } while (0)

    FakeCameraNode::FakeCameraNode(const rclcpp::NodeOptions &options)
        : rclcpp::Node("video_publisher", options) {
        this->loop_ = declare_param<long>(this, "loop", -1, "循环次数, -1表示无限循环");
        this->delay_ = declare_param<double>(this, "delay", 5.0, "初始延迟(s)");
        this->period_ = declare_param<double>(this, "period", 0.0, "循环间的间隔(s)");
        this->frame_id_ = declare_param<std::string>(this, "frame_id", "camera_optical_frame", "视频帧的ID");
        this->device_name_ = declare_param<std::string>(this, "device_name", "MER-230-168U3C", "设备名称(对应相机配置文件)");
        const std::string video = declare_param<std::string>(this, "video", "video.mp4", "视频文件名");
        const std::string topic_video = declare_param<std::string>(this, "topic_video", "/video", "话题: 视频");
        const std::string topic_raw = declare_param<std::string>(this, "topic_raw", "/camera/image_raw", "话题: 原始图像");
        const std::string topic_cam_info = declare_param<std::string>(this, "topic_cam_info", "/image_bayer/camera_info", "话题: 相机信息");
        const std::string camera_name = declare_param<std::string>(this, "camera_name", "dxi_camera", "相机名称");


        camera_info_manager_ = std::make_unique<camera_info_manager::CameraInfoManager>(this, camera_name);
        auto camera_info_url = "package://daheng_camera/config/" + this->device_name_ + ".yaml";
        RCLCPP_INFO(this->get_logger(), "[%s] Camera Info: %s", this->device_name_.c_str(), camera_info_url.c_str());
        if (camera_info_manager_->validateURL(camera_info_url)) {
            camera_info_manager_->loadCameraInfo(camera_info_url);
            msg_info_ = camera_info_manager_->getCameraInfo();
        } else {
            RCLCPP_FATAL(this->get_logger(), "Invalid camera[%s]  info URL: %s", this->device_name_.c_str(), camera_info_url.c_str());
            rclcpp::shutdown();
        }


        publisher_video_ = this->create_publisher<foxglove_msgs::msg::CompressedVideo>(topic_video, rclcpp::SensorDataQoS());
        publisher_raw_ = image_transport::create_camera_publisher(this, topic_raw, rmw_qos_profile_sensor_data);
        publisher_info_ = this->create_publisher<sensor_msgs::msg::CameraInfo>(topic_cam_info, 1);


        const std::filesystem::path dir = ament_index_cpp::get_package_share_directory("fake_camera");
        const auto file = dir / "data" / video;

        if (!std::filesystem::exists(file)) {
            RCLCPP_ERROR_STREAM(this->get_logger(), "Video file not found: " << file.string());
            return;
        } else {
            RCLCPP_INFO_STREAM(this->get_logger(), "Loading video file: " << file.string());
        }


        if (!load_video(file)) return;


        publish_thread_ = std::thread(&FakeCameraNode::publish_loop, this);
    }

    FakeCameraNode::~FakeCameraNode() {
        if (publish_thread_.joinable()) {
            publish_thread_.join();
        }
        reset();
    }


    void FakeCameraNode::reset() {
        format_ctx_ = nullptr;
        if (bsf_) bsf_ = nullptr;
        bsf_ctx_ = nullptr;
        video_stream_index_ = -1;
    }
    bool FakeCameraNode::load_video(const std::string &video_path) {
        reset();
        int ret;


        // 打开视频文件
        AVFormatContext *format_ctx = nullptr;
        ret = avformat_open_input(&format_ctx, video_path.c_str(), nullptr, nullptr);
        if (ret != 0) {
            AV_ERROR("Failed to open video file: ", ret);
            return false;
        } else {
            format_ctx_.reset(format_ctx);
        }

        // 获取视频流信息
        ret = avformat_find_stream_info(format_ctx_.get(), nullptr);
        if (ret < 0) {
            AV_ERROR("Failed to find stream info: ", ret);
            return false;
        }

        // 查找视频流
        for (unsigned int i = 0; i < format_ctx_->nb_streams; i++) {
            if (format_ctx_->streams[i]->codecpar->codec_type == AVMEDIA_TYPE_VIDEO) {
                video_stream_index_ = i;
                break;
            }
        }

        if (video_stream_index_ == -1) {
            RCLCPP_ERROR_STREAM(this->get_logger(), "Failed to find video stream");
            return false;
        }

        auto codec_id = format_ctx_->streams[video_stream_index_]->codecpar->codec_id;

        video_format_ = get_codec_name(codec_id);
        if (video_format_.empty()) {
            auto name = avcodec_get_name(codec_id);
            if (!name) name = "unknown";
            RCLCPP_ERROR_STREAM(this->get_logger(), "Unsupported video codec: " << name << ", need: h264/h265/vp9/av1");
            return false;
        } else {
            RCLCPP_INFO_STREAM(this->get_logger(), "Video format: " << video_format_);
        }

        const auto bsf_name = get_bsf_name(codec_id);

        if (bsf_name) {
            bsf_ = av_bsf_get_by_name(bsf_name);
            if (!bsf_) {
                RCLCPP_ERROR_STREAM(this->get_logger(), "Failed to find '" << bsf_name << "' bitstream filter");
                return false;
            }

            AVBSFContext *bsf_ctx = nullptr;
            ret = av_bsf_alloc(bsf_, &bsf_ctx);
            if (ret < 0) {
                AV_ERROR("Failed to allocate bitstream filter context: ", ret);
                return false;
            } else {
                bsf_ctx_.reset(bsf_ctx);
            }

            ret = avcodec_parameters_copy(bsf_ctx_->par_in, format_ctx_->streams[video_stream_index_]->codecpar);
            if (ret < 0) {
                AV_ERROR("Failed to copy video stream parameters to bitstream filter context: ", ret);
                return false;
            }

            ret = av_bsf_init(bsf_ctx_.get());
            if (ret < 0) {
                AV_ERROR("Failed to initialize bitstream filter: ", ret);
                return false;
            }
        }

        auto codec = avcodec_find_decoder(codec_id);
        if (!codec) {
            RCLCPP_ERROR_STREAM(this->get_logger(), "Failed to find decoder for " << video_format_);
            return false;
        }
        codec_ctx_.reset(avcodec_alloc_context3(codec));
        if (!codec_ctx_) {
            RCLCPP_ERROR(this->get_logger(), "Failed to allocate video decoder context");
            return false;
        }
        ret = avcodec_open2(codec_ctx_.get(), codec, nullptr);
        if (ret < 0) {
            AV_ERROR("Failed to open video decoder: ", ret);
            return false;
        }
        frame_raw_.reset(av_frame_alloc());
        if (!frame_raw_) {
            RCLCPP_ERROR(this->get_logger(), "Failed to allocate video frame");
            return false;
        }

        AVPixelFormat pix_fmt = (AVPixelFormat) format_ctx_->streams[video_stream_index_]->codecpar->format;
        if (pix_fmt != AV_PIX_FMT_RGB24) {// 转换到RGB格式
            auto &p = *format_ctx_->streams[video_stream_index_]->codecpar;
            sws_ctx_.reset(sws_getContext(p.width, p.height, (AVPixelFormat) p.format,
                                          p.width, p.height, AV_PIX_FMT_RGB24,
                                          SWS_POINT, nullptr,// 这里插值算法有待验证
                                          nullptr, nullptr));
            frame_rgb_.reset(av_frame_alloc());
            if (frame_rgb_) {
                frame_rgb_->width = p.width;
                frame_rgb_->height = p.height;
                frame_rgb_->format = AV_PIX_FMT_RGB24;
                av_frame_get_buffer(frame_rgb_.get(), 0);
            } else {
                RCLCPP_ERROR(this->get_logger(), "Failed to allocate video frame");
                return false;
            }
            need_cvt_color_ = true;
        } else {
            need_cvt_color_ = false;
        }


        return true;
    }
    void FakeCameraNode::publish_frame(AVPacket &packet) {
        const auto now = this->now();

        if (publisher_video_->get_subscription_count() > 0) {
            msg_video_.timestamp = now;
            msg_video_.data.resize(packet.size);
            memcpy(msg_video_.data.data(), packet.data, packet.size);
            publisher_video_->publish(msg_video_);
        }
        if (publisher_raw_.getNumSubscribers() > 0) {
            auto ret = avcodec_send_packet(codec_ctx_.get(), &packet);
            if (ret >= 0) {
                while (avcodec_receive_frame(codec_ctx_.get(), frame_raw_.get()) >= 0) {
                    msg_raw_.header.stamp = msg_info_.header.stamp = now;
                    // auto size = frame_raw_->height * frame_raw_->width * 3;
                    auto size = frame_rgb_->height * frame_rgb_->width * 3;
                    msg_raw_.data.resize(size);
                    if (need_cvt_color_) {
                        // 转换为RGB格式 (sws_scale)
                        // frame_rgb_->data[0] = msg_raw_.data.data();
                        ret = sws_scale(sws_ctx_.get(), frame_raw_->data,
                                        frame_raw_->linesize, 0, frame_raw_->height,
                                        frame_rgb_->data, frame_rgb_->linesize);
                        if (ret < 0) {
                            AV_ERROR("Failed to convert video frame to RGB: ", ret);
                            break;
                        }
                        memcpy(msg_raw_.data.data(), frame_rgb_->data[0], size);
                    } else {
                        memcpy(msg_raw_.data.data(), frame_raw_->data[0], size);
                    }
                    publisher_raw_.publish(msg_raw_, msg_info_);
                }
            } else {
                AV_ERROR("Failed to send packet to decoder: ", ret);
            }
        }
        if (publisher_info_->get_subscription_count() > 0) {
            msg_info_.header.stamp = now;
            publisher_info_->publish(msg_info_);
        }
    }
    bool FakeCameraNode::publish_video() {
        AVPacket packet;

        auto frame_rate = format_ctx_->streams[video_stream_index_]->avg_frame_rate;
        rclcpp::Rate loop_rate(double(frame_rate.num) / frame_rate.den);
        RCLCPP_INFO_STREAM(this->get_logger(), "Video FPS: " << (double(frame_rate.num) / frame_rate.den));

        msg_video_.frame_id = frame_id_;
        msg_video_.format = video_format_;

        msg_raw_.header.frame_id = frame_id_;
        msg_raw_.encoding = sensor_msgs::image_encodings::RGB8;
        msg_raw_.height = format_ctx_->streams[video_stream_index_]->codecpar->height;
        msg_raw_.width = format_ctx_->streams[video_stream_index_]->codecpar->width;
        msg_raw_.step = msg_raw_.width * 3;

        msg_info_.header.frame_id = frame_id_;


        TimeRecord tr_read, tr_bsf, tr_pub, tr_sleep, tr_all;
        tr_all.start();
        tr_read.start();
        while (rclcpp::ok() && av_read_frame(format_ctx_.get(), &packet) >= 0) {
            tr_read.stop();
            if (packet.stream_index == video_stream_index_) {
                if (bsf_ctx_) {
                    tr_bsf.start();
                    auto ret = av_bsf_send_packet(bsf_ctx_.get(), &packet);
                    tr_bsf.stop();
                    if (ret < 0) {
                        AV_ERROR("Failed to send packet to bitstream filter: ", ret);
                        return false;
                    }
                    tr_bsf.start();
                    while ((ret = av_bsf_receive_packet(bsf_ctx_.get(), &packet)) == 0) {
                        tr_bsf.stop();

                        tr_pub.start();
                        publish_frame(packet);
                        tr_pub.stop();

                        tr_all.stop();
                        tr_all.start();
                        tr_bsf.start();
                    }
                    if (ret != 0 && ret != AVERROR(EAGAIN) && ret != AVERROR_EOF) {
                        AV_ERROR("Failed to receive packet from bitstream filter: ", ret);
                        return false;
                    }
                } else {
                    tr_pub.start();
                    publish_frame(packet);
                    tr_pub.stop();

                    tr_all.stop();
                    tr_all.start();
                }
                av_packet_unref(&packet);

                tr_sleep.start();
                loop_rate.sleep();
                tr_sleep.stop();
                tr_read.start();
            }
        }
        RCLCPP_INFO_STREAM(this->get_logger(),
                           "Publish: " << tr_all.count_ << " frames"
                                       << ", duration: " << tr_all.time_ << " ms"
                                       << ", File FPS: " << (double(frame_rate.num) / frame_rate.den) << " fps"
                                       << ", Real FPS: " << tr_all.cps() << " fps");
        RCLCPP_INFO_STREAM(this->get_logger(),
                           "Time"
                                   << ": read: " << tr_read.info()
                                   << "; BSF: " << tr_bsf.info()
                                   << "; pub: " << tr_pub.info()
                                   << "; sleep: " << tr_sleep.info()
                                   << "; all: " << tr_all.info());

        auto ret = avformat_seek_file(format_ctx_.get(), video_stream_index_, 0, 0, 0, AVSEEK_FLAG_FRAME);
        if (ret < 0) {
            AV_ERROR("Failed to seek video file: ", ret);
            return false;
        }
        return true;
    }

    void FakeCameraNode::publish_loop() {
        RCLCPP_INFO_STREAM(this->get_logger(), "Publish Video start, loop: " << loop_ << ", delay: " << delay_ << " seconds, period: " << period_ << " seconds");
        if (delay_ > 0) {
            RCLCPP_INFO_STREAM(this->get_logger(), "Delay " << delay_ << " seconds before start");
            std::this_thread::sleep_for(std::chrono::milliseconds(uint64_t(delay_ * 1000)));
        }

        auto index = 0;
        while (rclcpp::ok() && (++index <= loop_ || loop_ < 0)) {
            RCLCPP_INFO_STREAM(this->get_logger(), "Publish Video, index: " << index);
            if (!publish_video()) break;
            if ((index < loop_ || loop_ < 0) && period_ > 0) {
                RCLCPP_INFO_STREAM(this->get_logger(), "Wait " << period_ << " seconds before next loop");
                std::this_thread::sleep_for(std::chrono::milliseconds(uint64_t(period_ * 1000)));
            }
        }
        RCLCPP_INFO_STREAM(this->get_logger(), "Publish Video finished");
        rclcpp::shutdown();
    }

    const char *FakeCameraNode::get_codec_name(AVCodecID codec_id) {
        switch (codec_id) {
            case AV_CODEC_ID_H264:
                return "h264";
            case AV_CODEC_ID_HEVC:
                return "h265";
            case AV_CODEC_ID_VP9:
                return "vp9";
            case AV_CODEC_ID_AV1:
                return "av1";
            default:
                return "";
        }
    }
    const char *FakeCameraNode::get_bsf_name(AVCodecID codec_id) {
        switch (codec_id) {
            case AV_CODEC_ID_H264:
                return "h264_mp4toannexb";
            case AV_CODEC_ID_HEVC:
                return "hevc_mp4toannexb";
            case AV_CODEC_ID_VP9:
                return nullptr;
            case AV_CODEC_ID_AV1:
                return "av1_frame_split";
            default:
                return nullptr;
        }
    }
#undef AV_ERROR
}// namespace fake_camera

#include "rclcpp_components/register_node_macro.hpp"

// Register the component with class_loader.
// This acts as a sort of entry point, allowing the component to be discoverable when its library
// is being loaded into a running process.
RCLCPP_COMPONENTS_REGISTER_NODE(fake_camera::FakeCameraNode)