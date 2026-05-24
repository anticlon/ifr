#ifndef IFR_ROS2_CV__PACKAGE_FAKE_CAMERA__NODE__HPP
#define IFR_ROS2_CV__PACKAGE_FAKE_CAMERA__NODE__HPP
#include "fake_camera/ffmpeg.hpp"
#include <ament_index_cpp/get_package_share_directory.hpp>
#include <camera_info_manager/camera_info_manager.hpp>
#include <foxglove_msgs/msg/compressed_video.hpp>
#include <ifr_interface/msg/detail/bayer_image__struct.hpp>
#include <ifr_interface/msg/detail/common_ptr__struct.hpp>
#include <image_transport/camera_publisher.hpp>
extern "C" {
#include <libavcodec/avcodec.h>
#include <libavformat/avformat.h>
#include <libavutil/avutil.h>
#include <libswscale/swscale.h>
}
#include <rclcpp/qos.hpp>
#include <rclcpp/rclcpp.hpp>
#include <string>


namespace fake_camera {
    class FakeCameraNode : public rclcpp::Node {
    public:
        FakeCameraNode(const rclcpp::NodeOptions &options = rclcpp::NodeOptions());
        ~FakeCameraNode();

    private:
        long loop_;
        double delay_;
        double period_;
        std::string frame_id_;
        std::string device_name_;
        AVFormatContextPtr format_ctx_;
        int video_stream_index_ = -1;
        std::string video_format_;// `h264`, `h265`, `vp9`, `av1`
        const AVBitStreamFilter *bsf_ = nullptr;
        AVBSFContextPtr bsf_ctx_;
        AVCodecContextPtr codec_ctx_;
        AVFramePtr frame_raw_;
        AVFramePtr frame_rgb_;

        SwsContextPtr sws_ctx_;
        bool need_cvt_color_ = false;


        foxglove_msgs::msg::CompressedVideo msg_video_;///<压缩视频
        sensor_msgs::msg::Image msg_raw_;              ///<原始图片
        sensor_msgs::msg::CameraInfo msg_info_;        ///<相机参数

        rclcpp::Publisher<foxglove_msgs::msg::CompressedVideo>::SharedPtr publisher_video_;///<压缩视频
        image_transport::CameraPublisher publisher_raw_;                                   ///<原始图片
        rclcpp::Publisher<sensor_msgs::msg::CameraInfo>::SharedPtr publisher_info_;        ///<相机参数

        std::unique_ptr<camera_info_manager::CameraInfoManager> camera_info_manager_;
        std::thread publish_thread_;

        void reset();
        bool load_video(const std::string &video_path);
        void publish_frame(AVPacket &packet);
        bool publish_video();
        void publish_loop();


        const char *get_codec_name(AVCodecID codec_id);
        const char *get_bsf_name(AVCodecID codec_id);
    };
}// namespace fake_camera
#endif// IFR_ROS2_CV__PACKAGE_FAKE_CAMERA__NODE__HPP
