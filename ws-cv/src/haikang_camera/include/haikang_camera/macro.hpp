#ifndef IFR_ROS2_CV__PACKAGE_HAIKANG_CAMERA__MACRO__HPP
#define IFR_ROS2_CV__PACKAGE_HAIKANG_CAMERA__MACRO__HPP
#include "Haikang/MvCameraControl.h"
#include <rclcpp/logger.hpp>
#include <rclcpp/logging.hpp>
#include <sstream>
namespace haikang_camera {


    /// @brief 将MV_STATUS转换为字符串
    [[nodiscard]] static std::string
    MV_STATUStoString(unsigned int stat) {
        switch (stat) {
            case MV_OK:
                return "GX_STATUS_SUCCESS, 成功";
            case MV_E_UNKNOW:
                return " MV_E_UNKNOW , 不期望发生的未明确指明的内部错误";
            case MV_E_PARAMETER:
                return "MV_E_PARAMETER,无效参数,一般是指针为NULL或输入的IP等参数格式无效";
            case MV_E_BUFOVER:
                return "MV_E_BUFOVER,缓存已满";
            default:
                return "UNKNOWN, " + std::to_string(stat);
        }
    }

    static inline std::string getLogMvStr(const std::string &expr, const unsigned int &status) {
        std::ostringstream oss;
        oss << expr << ": " << status << '(' << MV_STATUStoString(status) << ')';
        return oss.str();
    }

    /// @brief 输出MV日志
    /// @return 是否成功执行
    static inline bool logMvStatus(const rclcpp::Logger &logger, const std::string &str, unsigned int status, bool exit_on_bad = false, bool force = false) {
        if (!force && status == MV_OK) {
            RCLCPP_DEBUG_STREAM(logger, getLogMvStr(str, status));
            return true;
        } else if (exit_on_bad) {
            RCLCPP_FATAL_STREAM(logger, getLogMvStr(str, status));
            exit(status == MV_OK ? 1 : status);
        } else {
            RCLCPP_WARN_STREAM(logger, getLogMvStr(str, status));
            return false;
        }
    }

}// namespace haikang_camera

#define IFR_MV_CHECK_E(expr) IFR_MV_CHECK_SELECT(expr, true)
#define IFR_MV_CHECK_SELECT(expr, exit_on_bad) haikang_camera::logMvStatus(logger_, #expr, expr, exit_on_bad)
#define IFR_GX_SET(expr)                                               \
    do {                                                               \
        auto status = expr;                                            \
        if (status != GX_STATUS_SUCCESS) {                             \
            result.successful = false;                                 \
            result.reason = (#expr " = ") + GX_STATUStoString(status); \
            logGxStatus(logger_, #expr, status, false, true);          \
        }                                                              \
    } while (0)
#endif