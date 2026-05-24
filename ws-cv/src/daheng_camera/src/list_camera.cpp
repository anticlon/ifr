#include "Daheng/DxImageProc.h"
#include "Daheng/GxIAPI.h"
#include "daheng_camera/macro.hpp"
#include <ifr_common/common.h>
#include <iomanip>
#include <rclcpp/logging.hpp>
#include <rclcpp/rclcpp.hpp>

#include <opencv2/core.hpp>
#include <rclcpp/utilities.hpp>
#include <sstream>
/// @brief 大恒相机
namespace daheng_camera {


    class ListCamera : public rclcpp::Node {
        rclcpp::Logger logger_;

    public:
        ListCamera(const rclcpp::NodeOptions &options = rclcpp::NodeOptions())
            : rclcpp::Node("list_camera", options),
              logger_(this->get_logger()) {
            RCLCPP_INFO(this->get_logger(), "Listing Camera...");
            // 初始化库
            IFR_GX_CHECK_E(GXInitLib());

            uint32_t nDeviceNum = 0;
            {
                // 枚举设备列表
                auto emStatus = GXUpdateDeviceList(&nDeviceNum, 1000);
                if ((emStatus != GX_STATUS_SUCCESS) || (nDeviceNum <= 0)) {
                    logGxStatus(logger_, "无法找到任何Camera", emStatus, true, true);
                }
            }
            std::unique_ptr<GX_DEVICE_BASE_INFO[]> pBaseinfo(new GX_DEVICE_BASE_INFO[nDeviceNum]);
            {
                size_t nSize = nDeviceNum * sizeof(GX_DEVICE_BASE_INFO);
                // 获取所有设备的基础信息
                IFR_GX_CHECK_E(GXGetAllDeviceBaseInfo(pBaseinfo.get(), &nSize));
                IFR_ASSERT(nSize == nDeviceNum * sizeof(GX_DEVICE_BASE_INFO), "");
            }
            std::ostringstream oss;
            oss << "找到 " << nDeviceNum << " 个Camera:" << std::endl;
            oss << "no. 供应商 / 型号 / 序列号 / 显示名称 / 唯一标识符 / 用户定义名称 / 支持的访问状态 / 类型" << std::endl;
            for (size_t i = 0; i < nDeviceNum; ++i) {
                auto &info = pBaseinfo[i];
                std::string accessStatus;
                switch (info.accessStatus) {
                    case GX_ACCESS_STATUS_UNKNOWN:
                        accessStatus = "UNKNOWN";
                        break;
                    case GX_ACCESS_STATUS_READWRITE:
                        accessStatus = "RW";
                        break;
                    case GX_ACCESS_STATUS_READONLY:
                        accessStatus = "R";
                        break;
                    case GX_ACCESS_STATUS_NOACCESS:
                        accessStatus = "NO";
                        break;
                    default:
                        accessStatus = std::to_string(info.accessStatus);
                        break;
                }
                std::string deviceClass;
                switch (info.deviceClass) {
                    case GX_DEVICE_CLASS_UNKNOWN:
                        deviceClass = "UNKNOWN";
                    case GX_DEVICE_CLASS_USB2:
                        deviceClass = "USB2";
                    case GX_DEVICE_CLASS_GEV:
                        deviceClass = "GEV";
                    case GX_DEVICE_CLASS_U3V:
                        deviceClass = "U3V";
                    case GX_DEVICE_CLASS_SMART:
                        deviceClass = "SMART";
                    default:
                        accessStatus = std::to_string(info.accessStatus);
                        break;
                }
                oss << std::setw(2) << (i + 1) << ". " << info.szVendorName
                    << " / " << info.szModelName
                    << " / " << info.szSN
                    << " / " << info.szDisplayName
                    << " / " << info.szDeviceID
                    << " / " << info.szUserID
                    << " / " << accessStatus
                    << " / " << deviceClass
                    << std::endl;
            }
            RCLCPP_INFO(this->get_logger(), oss.str());
            IFR_GX_CHECK_E(GXCloseLib());
            rclcpp::shutdown();
        }
    };

}// namespace daheng_camera


// Register node as a component
#include "rclcpp_components/register_node_macro.hpp"
RCLCPP_COMPONENTS_REGISTER_NODE(daheng_camera::ListCamera)