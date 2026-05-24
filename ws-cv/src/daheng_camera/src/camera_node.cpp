#include "daheng_camera/camera.hpp"
#include "daheng_camera/macro.hpp"
#include <ifr_common/common.h>
#include <memory>
#include <optional>

/// @brief 大恒相机
namespace daheng_camera {


    class CameraNode : public rclcpp::Node {
        std::shared_ptr<Camera> cam;
        rclcpp::Logger logger_;

    public:
        explicit CameraNode(const rclcpp::NodeOptions &options = rclcpp::NodeOptions())
            : Node("DahengCamera", options), logger_(this->get_logger()) {
            IFR_GX_CHECK_E(GXInitLib());
            cam = std::make_shared<Camera>(this);
        }

        ~CameraNode() {
            cam.reset();
            IFR_GX_CHECK_E(GXCloseLib());
        }
    };


    class MultiCameraNode : public rclcpp::Node {
        std::vector<std::tuple<std::shared_ptr<Camera>, rclcpp::Node::SharedPtr>> cameras;
        rclcpp::Logger logger_;

    public:
        explicit MultiCameraNode(const rclcpp::NodeOptions &options = rclcpp::NodeOptions())
            : Node("DahengCameras", options), logger_(this->get_logger()) {
            RCLCPP_INFO(this->get_logger(), "Starting DahengCameras");
            auto types = this->declare_parameter("open_type", std::vector<std::string>{"index", "index"});
            auto ids = this->declare_parameter("cameras", std::vector<std::string>{"1", "2"});
            auto nss = this->declare_parameter("namespaces", std::vector<std::string>{"/cam1", "/cam2"});
            IFR_ASSERT(types.size() == ids.size() && ids.size() == nss.size(),
                       "length of 'open_type' and 'cameras' and 'namespaces' not equal: " +
                               std::to_string(types.size()) + " / " + std::to_string(ids.size()) + " / " + std::to_string(nss.size()));

            IFR_GX_CHECK_E(GXInitLib());
            RCLCPP_INFO_STREAM(this->get_logger(), "camera num: " << ids.size() << " ");
            for (size_t i = 0; i < ids.size(); ++i) {
                const auto &type = types[i];
                const auto &id = ids[i];
                const auto &ns = nss[i];

                RCLCPP_INFO_STREAM(this->get_logger(), "Camera: " << type << "/" << id << ", ns = " << ns);
                auto node = this->create_sub_node("cam" + std::to_string(i));
                auto camera = std::make_shared<Camera>(node.get(), ns, Camera::OpenParam{getGxOpenMode(type), id});
                this->cameras.emplace_back(camera, node);
            }
            RCLCPP_INFO(this->get_logger(), "Started DahengCameras");
        }

        GX_OPEN_MODE getGxOpenMode(const std::string &type) {
            std::string uType = type;
            std::transform(uType.begin(), uType.end(), uType.begin(), ::toupper);
            if (uType.find("SN") != std::string::npos) return GX_OPEN_SN;
            if (uType.find("IP") != std::string::npos) return GX_OPEN_IP;
            if (uType.find("MAC") != std::string::npos) return GX_OPEN_MAC;
            if (uType.find("INDEX") != std::string::npos || uType.find("IDX") != std::string::npos) return GX_OPEN_INDEX;
            if (uType.find("USERID") != std::string::npos) return GX_OPEN_USERID;
            IFR_ASSERT(0, "UNKNOWN GX_OPEN_MODE: " + type);
        }

        ~MultiCameraNode() {
            cameras.clear();
            IFR_GX_CHECK_E(GXCloseLib());
        }
    };

}// namespace daheng_camera


// Register node as a component
#include "rclcpp_components/register_node_macro.hpp"
RCLCPP_COMPONENTS_REGISTER_NODE(daheng_camera::CameraNode)
RCLCPP_COMPONENTS_REGISTER_NODE(daheng_camera::MultiCameraNode)
