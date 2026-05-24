#ifndef IFR_ROS2_CV__PACKAGE_FAKE_CAMERA__FFMPEG__HPP
#define IFR_ROS2_CV__PACKAGE_FAKE_CAMERA__FFMPEG__HPP
extern "C" {
#include <libavformat/avformat.h>
#include <libswscale/swscale.h>
}
#include <memory>
namespace fake_camera {
    struct AVFormatContextDeleter {
        void operator()(AVFormatContext *ctx) const {
            if (ctx) {
                avformat_close_input(&ctx);
            }
        }
    };

    struct AVBSFContextDeleter {
        void operator()(AVBSFContext *ctx) const {
            if (ctx) {
                av_bsf_free(&ctx);
            }
        }
    };

    struct AVCodecContextDeleter {
        void operator()(AVCodecContext *ctx) const {
            if (ctx) {
                avcodec_free_context(&ctx);
            }
        }
    };

    struct AVFrameDeleter {
        void operator()(AVFrame *frame) const {
            if (frame) {
                av_frame_free(&frame);
            }
        }
    };

    struct SwsContextDeleter {
        void operator()(SwsContext *ctx) const {
            if (ctx) {
                sws_freeContext(ctx);
            }
        }
    };

    using AVFormatContextPtr = std::unique_ptr<AVFormatContext, AVFormatContextDeleter>;
    using AVBSFContextPtr = std::unique_ptr<AVBSFContext, AVBSFContextDeleter>;
    using AVCodecContextPtr = std::unique_ptr<AVCodecContext, AVCodecContextDeleter>;
    using AVFramePtr = std::unique_ptr<AVFrame, AVFrameDeleter>;
    using SwsContextPtr = std::unique_ptr<SwsContext, SwsContextDeleter>;
}// namespace fake_camera
#endif// IFR_ROS2_CV__PACKAGE_FAKE_CAMERA__FFMPEG__HPP
