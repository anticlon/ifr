#ifndef IFR_ROS2_CV__PACKAGE_DAHENG_CAMERA__CAMERA__HPP
#define IFR_ROS2_CV__PACKAGE_DAHENG_CAMERA__CAMERA__HPP
#include "Daheng/DxImageProc.h"
#include "Daheng/GxIAPI.h"
#include "camera_info_manager/camera_info_manager.hpp"
#include "daheng_camera/mem_manager.h"
#include "ifr_interface/msg/bayer_image.hpp"
#include "ifr_interface/msg/common_ptr.hpp"
#include "image_transport/image_transport.hpp"
#include "rclcpp/logging.hpp"
#include "rclcpp/node.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/camera_info.hpp"
#include "sensor_msgs/msg/image.hpp"
#include "std_srvs/srv/set_bool.hpp"
#include <functional>
#include <limits>
#include <memory>
#include <std_srvs/srv/detail/set_bool__struct.hpp>
namespace daheng_camera {


    class Camera {
    public:
        using OpenParam = std::tuple<GX_OPEN_MODE, std::string>;

    private:
        rclcpp::Node *const node_;
        rclcpp::Logger logger_;
        const OpenParam open_;
        std::thread capture_thread_;
        bool need_run = false;
        MemManager<PGX_FRAME_BUFFER> mem_manager;

    public:
        explicit Camera(rclcpp::Node *node, std::string prefix = "", OpenParam open = {GX_OPEN_INDEX, "1"});

        ~Camera();

        void initLib();
        void uninitLib();


        /// @brief 初始化相机
        void initCamera();

        /// @brief 开启相机
        /// @param result[out] 如果给定, 则在发生错误时不会退出程序, 仅会返回false并填充此字段
        bool startCamera(std::string *result = nullptr);

        /// @brief 停止相机
        /// @param result[out] 如果给定, 则在发生错误时不会退出程序, 仅会返回false并填充此字段
        bool stopCamera(std::string *result = nullptr);

        /// @brief 关闭相机
        void closeCamera();

    private:
        //IO
        image_transport::CameraPublisher publisher_raw;                                        ///<Raw图片
        rclcpp::Publisher<sensor_msgs::msg::CameraInfo>::SharedPtr publisher_info;             ///<相机参数
        rclcpp::Publisher<ifr_interface::msg::BayerImage>::SharedPtr publisher_bayer;          ///<Bayer图片
        rclcpp::Subscription<ifr_interface::msg::CommonPtr>::SharedPtr subscription_return_ptr;///<Bayer指针归还
        rclcpp::Service<std_srvs::srv::SetBool>::SharedPtr srv_open;                           ///<开启/关闭相机采集

        //Param
        std::string camera_name_;///< 相机名称
        std::string frame_name_; ///< 坐标系名称
        bool flip_image;         ///< 是否翻转图像
        int64_t cvtype;          ///< 转换模式

        //std::shared_ptr<rclcpp::ParameterEventHandler> param_handler;                             ///< 参数监听句柄
        rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr params_callback_handle_;///< 监听回调句柄


        //Camera
        GX_DEV_HANDLE m_hDevice = {}; ///< 相机句柄
        std::string device_model_name;///< 设备型号名称 (如 MER-230-168U3C )
        std::string serial_number;    ///< 设备SN码
        uint8_t m_pixelColorType;     ///< 像素颜色格式 (0~2bit = 格式, RG,GB,GR,BG), (3~7bit = 位深-1)
        int64_t m_nImageWidth, m_nImageHeight, m_bColorFilter;

        //IO Data
        std::unique_ptr<camera_info_manager::CameraInfoManager> camera_info_manager_;
        sensor_msgs::msg::CameraInfo camera_info_msg_;
        sensor_msgs::msg::Image image_msg_;
        ifr_interface::msg::BayerImage image_bayer_msg_;


        /// @brief 指针释放订阅回调
        void return_ptr_callback(const ifr_interface::msg::CommonPtr::SharedPtr msg);

        /// @brief 指针释放
        void BufReleaseCallback(PGX_FRAME_BUFFER ptr);

        /// @brief 参数修改回调
        void parameterCallback(const rclcpp::Parameter &param, rcl_interfaces::msg::SetParametersResult &result);

        /// @brief 参数修改回调
        rcl_interfaces::msg::SetParametersResult parametersCallback(const std::vector<rclcpp::Parameter> &parameters);

        /// @brief 开启/关闭相机采集回调
        void handle_start_stop_service(const std_srvs::srv::SetBool::Request::SharedPtr request, std_srvs::srv::SetBool::Response::SharedPtr response);

        /// @brief 声明参数
        void init_params();


        /// @brief 声明相机设置
        /// @tparam CMD 功能命令, 仅支持INT或者FLOAT类型
        /// @param name ros中参数名称
        /// @param desc_ 描述此参数的字符串
        template<GX_FEATURE_ID CMD>
        GX_STATUS declare_camera_setting(const std::string &name, const std::string &desc_) {
            ///获取功能值的类型
            static constexpr const auto type = ((static_cast<uint32_t>(CMD) >> 28) & 0x7) << 28;
            static_assert(type == GX_FEATURE_INT || type == GX_FEATURE_FLOAT, "GX_FEATURE_ID must be an integer or floating point type");
            rcl_interfaces::msg::ParameterDescriptor desc{};
            desc.description = desc_;
            GX_STATUS stat;
            if constexpr (type == GX_FEATURE_FLOAT) {
                GX_FLOAT_RANGE r;
                double val;
                stat = GXGetFloatRange(m_hDevice, CMD, &r);
                if (stat != GX_STATUS_SUCCESS) return stat;
                auto inc = r.bIncIsValid ? r.dInc : std::numeric_limits<double>::epsilon();
                add_param_range_desc(desc, r.dMin, inc, r.dMax);
                stat = GXGetFloat(m_hDevice, CMD, &val);
                RCLCPP_DEBUG_STREAM(logger_, "DxI Range(d): " << name << " " << r.dMin << "~" << r.dMax
                                                              << ", " << inc << " -> " << val);
                if (stat != GX_STATUS_SUCCESS) return stat;
                node_->declare_parameter(name, val, desc);
            } else {
                GX_INT_RANGE r;
                int64_t val;
                stat = GXGetIntRange(m_hDevice, CMD, &r);
                if (stat != GX_STATUS_SUCCESS) return stat;
                add_param_range_desc(desc, r.nMin, r.nInc, r.nMax);
                stat = GXGetInt(m_hDevice, CMD, &val);
                RCLCPP_DEBUG_STREAM(logger_, "DxI Range(i): " << name << " " << r.nMin << "~" << r.nMax
                                                              << ", " << r.nInc << " -> " << val);
                if (stat != GX_STATUS_SUCCESS) return stat;
                node_->declare_parameter(name, val, desc);
            }
            return GX_STATUS_SUCCESS;
        }

        /// @brief 添加参数范围描述
        template<class Desc, class F, class S, class T>
        static void add_param_range_desc(Desc &desc, F from, S step, T to) {
            static constexpr const bool isF = std::is_floating_point_v<F> || std::is_floating_point_v<S> || std::is_floating_point_v<T>;
            using Range = std::conditional_t<isF, rcl_interfaces::msg::FloatingPointRange, rcl_interfaces::msg::IntegerRange>;
            Range range;
            range.from_value = from;
            range.step = step;
            range.to_value = to;
            if constexpr (isF)
                desc.floating_point_range.push_back(range);
            else
                desc.integer_range.push_back(range);
        }
    };
}// namespace daheng_camera
#endif// IFR_ROS2_CV__PACKAGE_DAHENG_CAMERA__CAMERA__HPP
