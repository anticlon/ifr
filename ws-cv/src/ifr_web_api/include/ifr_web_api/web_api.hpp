#ifndef IFR_ROS2_CV__PACKAGE_IFR_WEB_API__WEB_API__HPP
#define IFR_ROS2_CV__PACKAGE_IFR_WEB_API__WEB_API__HPP
#include "mongoose/mongoose.h"
#include <cstring>
#include <string>
namespace ifr_web_api {
    class WebAPI {
         /**
         * @brief 初始化服务器
         * @param async 是否异步, false=直接在当前线程循环
         */
        void init(const std::string &url = "0.0.0.0:8001", bool async = false);
    };
}// namespace ifr_web_api

#endif// IFR_ROS2_CV__PACKAGE_IFR_WEB_API__WEB_API__HPP
