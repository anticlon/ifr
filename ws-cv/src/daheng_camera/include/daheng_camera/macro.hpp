#ifndef IFR_ROS2_CV__PACKAGE_DAHENG_CAMERA__MACRO__HPP
#define IFR_ROS2_CV__PACKAGE_DAHENG_CAMERA__MACRO__HPP
#include "Daheng/GxIAPI.h"
#include <rclcpp/logger.hpp>
#include <rclcpp/logging.hpp>
#include <sstream>
namespace daheng_camera {
    /// @brief 将GX_STATUS转换为字符串
    [[nodiscard]] static std::string GX_STATUStoString(GX_STATUS stat) {
        switch (stat) {
            case GX_STATUS_SUCCESS:
                return "GX_STATUS_SUCCESS, 成功";
            case GX_STATUS_ERROR:
                return "GX_STATUS_ERROR, 不期望发生的未明确指明的内部错误";
            case GX_STATUS_NOT_FOUND_TL:
                return "GX_STATUS_NOT_FOUND_TL, 找不到TL库";
            case GX_STATUS_NOT_FOUND_DEVICE:
                return "GX_STATUS_NOT_FOUND_DEVICE, 找不到设备";
            case GX_STATUS_OFFLINE:
                return "GX_STATUS_OFFLINE, 当前设备为掉线状态";
            case GX_STATUS_INVALID_PARAMETER:
                return "GX_STATUS_INVALID_PARAMETER,无效参数,一般是指针为NULL或输入的IP等参数格式无效";
            case GX_STATUS_INVALID_HANDLE:
                return "GX_STATUS_INVALID_HANDLE, 无效句柄";
            case GX_STATUS_INVALID_CALL:
                return "GX_STATUS_INVALID_CALL, 无效的接口调用,专指软件接口逻辑错误";
            case GX_STATUS_INVALID_ACCESS:
                return "GX_STATUS_INVALID_ACCESS, 功能当前不可访问或设备访问模式错误";
            case GX_STATUS_NEED_MORE_BUFFER:
                return "GX_STATUS_NEED_MORE_BUFFER, 用户申请的buffer不足:读操作时用户输入buffersize小于实际需要";
            case GX_STATUS_ERROR_TYPE:
                return "GX_STATUS_ERROR_TYPE, 用户使用的FeatureID类型错误, 比如整型接口使用了浮点型的功能码";
            case GX_STATUS_OUT_OF_RANGE:
                return "GX_STATUS_OUT_OF_RANGE, 用户写入的值越界";
            case GX_STATUS_NOT_IMPLEMENTED:
                return "GX_STATUS_NOT_IMPLEMENTED, 当前不支持的功能";
            case GX_STATUS_NOT_INIT_API:
                return "GX_STATUS_NOT_INIT_API, 没有调用初始化接口";
            case GX_STATUS_TIMEOUT:
                return "GX_STATUS_TIMEOUT, 超时错误";
            default:
                return "UNKNOWN, " + std::to_string(stat);
        }
    }


    static inline std::string getLogGxStr(const std::string &expr, const GX_STATUS &status) {
        std::ostringstream oss;
        oss << expr << ": " << status << '(' << GX_STATUStoString(status) << ')';
        return oss.str();
    }


    static inline bool checkGxResult(const std::string &expr, const GX_STATUS &status, std::string &result) {
        result = getLogGxStr(expr, status);
        return status == GX_STATUS_SUCCESS;
    }

    /// @brief 输出Gx日志
    /// @return 是否成功执行
    static inline bool logGxStatus(const rclcpp::Logger &logger, const std::string &str, GX_STATUS status, bool exit_on_bad = false, bool force = false) {
        if (!force && status == GX_STATUS_SUCCESS) {
            RCLCPP_DEBUG_STREAM(logger, getLogGxStr(str, status));
            return true;
        } else if (exit_on_bad) {
            RCLCPP_FATAL_STREAM(logger, getLogGxStr(str, status));
            exit(status == GX_STATUS_SUCCESS ? 1 : status);
        } else {
            RCLCPP_WARN_STREAM(logger, getLogGxStr(str, status));
            return false;
        }
    }
}// namespace daheng_camera

#define IFR_GX_CHECK(expr) IFR_GX_CHECK_SELECT(expr, false)
#define IFR_GX_CHECK_E(expr) IFR_GX_CHECK_SELECT(expr, true)
#define IFR_GX_CHECK_SELECT(expr, exit_on_bad) daheng_camera::logGxStatus(logger_, #expr, expr, exit_on_bad)
#define IFR_GX_RUN_RESULT(expr, result) daheng_camera::checkGxResult(#expr, expr, result)

#endif// IFR_ROS2_CV__PACKAGE_DAHENG_CAMERA__MACRO__HPP
