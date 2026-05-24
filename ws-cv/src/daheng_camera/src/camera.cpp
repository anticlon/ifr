#include "daheng_camera/camera.hpp"
#include "daheng_camera/macro.hpp"
#include "ifr_watcher/cpu_watcher.hpp"
#include <chrono>
#include <rclcpp/utilities.hpp>
#include <sensor_msgs/image_encodings.hpp>
#include <string>

namespace daheng_camera {

    using std::placeholders::_1;
    using std::placeholders::_2;

    Camera::Camera(rclcpp::Node *node, std::string prefix, OpenParam open)
        : node_(node), logger_(node_->get_logger()), open_(open),
          mem_manager(std::bind(&Camera::BufReleaseCallback, this, _1)) {
        RCLCPP_INFO_STREAM(logger_, "Creating camera: '" << prefix << '\'');
        initCamera();
        init_params();


        camera_name_ = node_->declare_parameter("camera_name", serial_number);
        frame_name_ = node_->declare_parameter("frame_id", "camera_optical_frame");
        camera_info_manager_ = std::make_unique<camera_info_manager::CameraInfoManager>(node_, camera_name_);
        // auto camera_info_url = this->declare_parameter("camera_info_url", );
        auto camera_info_url = "package://daheng_camera/config/" + device_model_name + ".yaml";
        RCLCPP_INFO(logger_, "[%s] Camera Info: %s", device_model_name.c_str(), camera_info_url.c_str());
        if (camera_info_manager_->validateURL(camera_info_url)) {
            camera_info_manager_->loadCameraInfo(camera_info_url);
            camera_info_msg_ = camera_info_manager_->getCameraInfo();
        } else {
            RCLCPP_FATAL(logger_, "Invalid camera[%s]  info URL: %s", device_model_name.c_str(), camera_info_url.c_str());
            rclcpp::shutdown();
        }

        image_bayer_msg_.header.frame_id = camera_info_msg_.header.frame_id = image_msg_.header.frame_id = frame_name_;

        publisher_raw = image_transport::create_camera_publisher(node_, prefix + "/camera/image_raw", node_->declare_parameter("use_sensor_data_qos", false) ? rmw_qos_profile_sensor_data : rmw_qos_profile_default);

        publisher_info = node_->create_publisher<sensor_msgs::msg::CameraInfo>(prefix + "/image_bayer/camera_info", 1);
        publisher_bayer = node_->create_publisher<ifr_interface::msg::BayerImage>(prefix + "/image_bayer/image", 1);
        subscription_return_ptr = node_->create_subscription<ifr_interface::msg::CommonPtr>(prefix + "/image_bayer/return_ptr", rclcpp::QoS(rclcpp::KeepAll()), std::bind(&Camera::return_ptr_callback, this, _1));
        srv_open = node_->create_service<std_srvs::srv::SetBool>(prefix + "/camera/control", std::bind(&Camera::handle_start_stop_service, this, _1, _2));


        startCamera();
    }


    Camera::~Camera() {
        stopCamera();
        closeCamera();
    }


    void Camera::initLib() {
        RCLCPP_INFO(logger_, "Initing Lib...");
        IFR_GX_CHECK_E(GXInitLib());
    }


    void Camera::uninitLib() {
        RCLCPP_INFO(logger_, "UnIniting Camera...");
        IFR_GX_CHECK_E(GXCloseLib());
    }

    void Camera::initCamera() {
        RCLCPP_INFO(logger_, "Initing Camera...");
        GX_OPEN_PARAM openParam;
        openParam.accessMode = GX_ACCESS_EXCLUSIVE;
        auto &[openMode, openId] = open_;
        openParam.openMode = openMode;
        openParam.pszContent = const_cast<char *>(openId.c_str());

        {
            uint32_t nDeviceNum = 0;
            // 枚举设备列表
            auto emStatus = GXUpdateDeviceList(&nDeviceNum, 1000);
            if ((emStatus != GX_STATUS_SUCCESS) || (nDeviceNum <= 0)) {
                logGxStatus(logger_, "无法找到任何Camera", emStatus, true, true);
            }
        }

        //打开设备
        RCLCPP_INFO_STREAM(logger_, "Opening " << openParam.pszContent);
        IFR_GX_CHECK_E(GXOpenDevice(&openParam, &m_hDevice));
        {
            size_t len = 64;
            char pszValue[64];
            IFR_GX_CHECK_E(GXGetString(m_hDevice, GX_STRING_DEVICE_MODEL_NAME, pszValue, &len));
            --len;
            device_model_name.resize(len);
            for (size_t i = 0; i < len; ++i) device_model_name[i] = std::toupper(pszValue[i]);
        }
        {
            size_t len = 128;
            char pszValue[len];
            IFR_GX_CHECK_E(GXGetString(m_hDevice, GX_STRING_DEVICE_SERIAL_NUMBER, pszValue, &len));
            --len;
            serial_number.resize(len);
            for (size_t i = 0; i < len; ++i) serial_number[i] = pszValue[i];
        }
        // set_param_use_trigger();
        // set_param_fps();

        //设置采集模式连续采集
        IFR_GX_CHECK(GXSetEnum(m_hDevice, GX_ENUM_ACQUISITION_MODE, GX_ACQ_MODE_CONTINUOUS));
        IFR_GX_CHECK(GXSetInt(m_hDevice, GX_INT_ACQUISITION_SPEED_LEVEL, 1));
        IFR_GX_CHECK(GXSetEnum(m_hDevice, GX_ENUM_BALANCE_WHITE_AUTO, GX_BALANCE_WHITE_AUTO_OFF));
        //关闭自动曝光
        IFR_GX_CHECK(GXSetEnum(m_hDevice, GX_ENUM_EXPOSURE_AUTO, GX_EXPOSURE_AUTO_OFF));
        //设置全域曝光
        IFR_GX_CHECK(GXSetEnum(m_hDevice, GX_ENUM_SENSOR_SHUTTER_MODE, GX_SENSOR_SHUTTER_MODE_GLOBAL));


        IFR_GX_CHECK_E(GXGetInt(m_hDevice, GX_INT_SENSOR_WIDTH, &m_nImageWidth));  // 获取宽度
        IFR_GX_CHECK_E(GXGetInt(m_hDevice, GX_INT_SENSOR_HEIGHT, &m_nImageHeight));// 获取高度
        IFR_GX_CHECK_E(GXSetInt(m_hDevice, GX_INT_OFFSET_X, 0));
        IFR_GX_CHECK_E(GXSetInt(m_hDevice, GX_INT_OFFSET_Y, 0));
        IFR_GX_CHECK_E(GXSetInt(m_hDevice, GX_INT_WIDTH, m_nImageWidth));  // 获取宽度
        IFR_GX_CHECK_E(GXSetInt(m_hDevice, GX_INT_HEIGHT, m_nImageHeight));// 获取高度

        RCLCPP_INFO(logger_, "camera size (%dx%d)", m_nImageWidth, m_nImageHeight);
        if (!(m_nImageHeight > 0 && m_nImageWidth > 0)) {
            logGxStatus(logger_, "Open camera fail", GX_STATUS_ERROR, true, true);
        }
        //判断相机是否支持bayer格式
        IFR_GX_CHECK_E(GXGetEnum(m_hDevice, GX_ENUM_PIXEL_COLOR_FILTER, &m_bColorFilter));
        if (m_bColorFilter == GX_COLOR_FILTER_BAYER_RG) {
            int64_t m_nPixelColorFilter = 0;
            IFR_GX_CHECK_E(GXGetEnum(m_hDevice, GX_ENUM_PIXEL_SIZE, &m_nPixelColorFilter));
            if (m_nPixelColorFilter != GX_PIXEL_SIZE_BPP8) {
                RCLCPP_FATAL_STREAM(logger_, "Non 8-bit pixel format not supported " << m_nPixelColorFilter);
                exit(-1);
            }
            m_pixelColorType = static_cast<uint8_t>(((m_nPixelColorFilter - 1) << 2) + (m_bColorFilter - 1));
            //GX_PIXEL_COLOR_FILTER_ENTRY
            //GX_PIXEL_SIZE_ENTRY
        } else {
            RCLCPP_FATAL_STREAM(logger_, "Bad Bayer format not supported: " << m_bColorFilter);
            exit(-1);
        }

        //设置采集 buffer 个数
        IFR_GX_CHECK(GXSetAcqusitionBufferNumber(m_hDevice, 50));


        //初始化图像数据
        image_msg_.data.reserve(m_nImageHeight * m_nImageWidth);
        image_msg_.height = m_nImageHeight;
        image_msg_.width = m_nImageWidth;
        image_msg_.step = m_nImageWidth;
        image_msg_.data.resize(m_nImageWidth * m_nImageHeight);
        image_msg_.header.frame_id = frame_name_;
        image_msg_.encoding = sensor_msgs::image_encodings::BAYER_RGGB8;

        image_bayer_msg_.type = m_pixelColorType;
        image_bayer_msg_.height = m_nImageHeight;
        image_bayer_msg_.width = m_nImageWidth;

        this->need_run = true;
        this->capture_thread_ = std::thread([this]() {
            ifr_watcher::cpu::RegisterClient cpu_watcher{"capture", node_};
            PGX_FRAME_BUFFER pFrame = NULL;
            RCLCPP_INFO(logger_, "Camera Thread running...");
            auto lst = std::chrono::high_resolution_clock::now();
            while (rclcpp::ok() && this->need_run) {
                auto status = GXDQBuf(m_hDevice, &pFrame, 1000);
                if (status != GX_STATUS_SUCCESS) continue;
                image_bayer_msg_.header.stamp = camera_info_msg_.header.stamp = image_msg_.header.stamp = node_->now();
                auto bc = publisher_bayer->get_subscription_count();
                if (bc > 0) {
                    image_bayer_msg_.ctime = pFrame->nTimestamp;
                    image_bayer_msg_.data = reinterpret_cast<uint64_t>(pFrame->pImgBuf);
                    publisher_bayer->publish(image_bayer_msg_);
                    publisher_info->publish(camera_info_msg_);
                    mem_manager.addMem(pFrame, static_cast<int>(bc));
                }
                auto now = std::chrono::high_resolution_clock::now();
                if ((now - lst) > std::chrono::milliseconds(500) && publisher_raw.getNumSubscribers() > 0) {
                    lst = now;
                    memcpy(image_msg_.data.data(), pFrame->pImgBuf, pFrame->nHeight * pFrame->nWidth);
                    publisher_raw.publish(image_msg_, camera_info_msg_);
                }
                if (bc <= 0) GXQBuf(m_hDevice, pFrame);
            }
        });
        RCLCPP_INFO(logger_, "Success Init Camera");
    }

    bool Camera::startCamera(std::string *result) {
        RCLCPP_INFO(logger_, "Starting Camera...");
        bool ok = true;
        if (result) {
            ok = IFR_GX_RUN_RESULT(GXStreamOn(m_hDevice), *result);
        } else {
            IFR_GX_CHECK_E(GXStreamOn(m_hDevice));
        }
        RCLCPP_INFO(logger_, "%s Start Camera", ok ? "Success" : "Failed");
        return ok;
    }

    bool Camera::stopCamera(std::string *result) {
        RCLCPP_INFO(logger_, "Stopping Camera...");
        bool ok = true;
        if (result) {
            ok = IFR_GX_RUN_RESULT(GXStreamOff(m_hDevice), *result);
        } else {
            IFR_GX_CHECK_E(GXStreamOff(m_hDevice));
        }
        RCLCPP_INFO(logger_, "%s Stop Camera", ok ? "Success" : "Failed");
        return ok;
    }

    void Camera::closeCamera() {
        RCLCPP_INFO(logger_, "Closing Camera...");
        this->need_run = false;
        if (capture_thread_.joinable()) capture_thread_.join();
        IFR_GX_CHECK_E(GXCloseDevice(m_hDevice));
        m_hDevice = {};
        RCLCPP_INFO(logger_, "Success Close Camera");
    }

    void Camera::handle_start_stop_service(const std_srvs::srv::SetBool::Request::SharedPtr req, std_srvs::srv::SetBool::Response::SharedPtr resp) {
        if (req->data) {
            resp->success = startCamera(&resp->message);
        } else {
            resp->success = stopCamera(&resp->message);
        }
    }

    void Camera::return_ptr_callback(const ifr_interface::msg::CommonPtr::SharedPtr msg) {
        mem_manager.returnMem(reinterpret_cast<PGX_FRAME_BUFFER>(msg->ptr));
    }

    void Camera::BufReleaseCallback(PGX_FRAME_BUFFER ptr) {
        GXQBuf(m_hDevice, ptr);
    }

    void Camera::parameterCallback(const rclcpp::Parameter &param, rcl_interfaces::msg::SetParametersResult &result) {
#define IFR_GX_SET(expr)                                               \
    do {                                                               \
        auto status = expr;                                            \
        if (status != GX_STATUS_SUCCESS) {                             \
            result.successful = false;                                 \
            result.reason = (#expr " = ") + GX_STATUStoString(status); \
            logGxStatus(logger_, #expr, status, false, true);          \
        }                                                              \
    } while (0)
        const auto &name = param.get_name();
        if (name == "exposure_time") {
            IFR_GX_SET(GXSetFloat(this->m_hDevice, GX_FLOAT_EXPOSURE_TIME, param.as_double()));
        } else if (name == "fps") {
            if (param.as_double() > 0) {
                IFR_GX_SET(GXSetFloat(m_hDevice, GX_FLOAT_ACQUISITION_FRAME_RATE, param.as_double()));
                IFR_GX_SET(GXSetEnum(m_hDevice, GX_ENUM_ACQUISITION_FRAME_RATE_MODE, GX_ACQUISITION_FRAME_RATE_MODE_ON));
            } else {
                IFR_GX_SET(GXSetEnum(m_hDevice, GX_ENUM_ACQUISITION_FRAME_RATE_MODE, GX_ACQUISITION_FRAME_RATE_MODE_OFF));
            }
        } else if (name == "use_trigger") {
            if (param.as_int() >= 0) {
                IFR_GX_SET(GXSetEnum(this->m_hDevice, GX_ENUM_TRIGGER_MODE, GX_TRIGGER_MODE_ON));
                IFR_GX_SET(GXSetEnum(this->m_hDevice, GX_ENUM_TRIGGER_SWITCH, GX_TRIGGER_SWITCH_ON));
                IFR_GX_SET(GXSetEnum(this->m_hDevice, GX_ENUM_TRIGGER_SOURCE, param.as_int()));
                IFR_GX_SET(GXSetEnum(this->m_hDevice, GX_ENUM_TRIGGER_ACTIVATION, GX_TRIGGER_ACTIVATION_RISINGEDGE));
                IFR_GX_SET(GXSetFloat(this->m_hDevice, GX_FLOAT_TRIGGER_FILTER_RAISING, 0.0f));
                IFR_GX_SET(GXSetEnum(this->m_hDevice, GX_ENUM_TRIGGER_SELECTOR, GX_ENUM_TRIGGER_SELECTOR_FRAME_START));
                IFR_GX_SET(GXSetEnum(this->m_hDevice, GX_ENUM_LINE_MODE,
                                     GX_ENUM_LINE_MODE_INPUT));
            } else {
                IFR_GX_SET(GXSetEnum(this->m_hDevice, GX_ENUM_TRIGGER_SWITCH, GX_TRIGGER_SWITCH_OFF));
                IFR_GX_SET(GXSetEnum(this->m_hDevice, GX_ENUM_TRIGGER_MODE, GX_TRIGGER_MODE_OFF));
            }
        } else if (name == "cvtype") {
            auto cvt = param.as_int();
            if (0 <= cvt && cvt <= 2) {
                this->cvtype = cvt;
            } else {
                result.successful = false;
                result.reason = "Cvtype out of range(0~2): " + std::to_string(cvt);
            }
        } else if (name == "flip") {
            this->flip_image = param.as_bool();
        } else if (name == "analog_gain") {
            IFR_GX_SET(GXSetEnum(m_hDevice, GX_ENUM_GAIN_SELECTOR, GX_GAIN_SELECTOR_ALL));
            IFR_GX_SET(GXSetFloat(m_hDevice, GX_FLOAT_GAIN, param.as_double()));
        } else if (name == "rgb_gain.r") {
            IFR_GX_SET(GXSetEnum(m_hDevice, GX_ENUM_GAIN_SELECTOR, GX_GAIN_SELECTOR_RED));
            IFR_GX_SET(GXSetFloat(m_hDevice, GX_FLOAT_GAIN, param.as_double()));
        } else if (name == "rgb_gain.g") {
            IFR_GX_SET(GXSetEnum(m_hDevice, GX_ENUM_GAIN_SELECTOR, GX_GAIN_SELECTOR_GREEN));
            IFR_GX_SET(GXSetFloat(m_hDevice, GX_FLOAT_GAIN, param.as_double()));
        } else if (name == "rgb_gain.b") {
            IFR_GX_SET(GXSetEnum(m_hDevice, GX_ENUM_GAIN_SELECTOR, GX_GAIN_SELECTOR_BLUE));
            IFR_GX_SET(GXSetFloat(m_hDevice, GX_FLOAT_GAIN, param.as_double()));
        } else if (name == "rgb_balance.r") {
            IFR_GX_SET(GXSetEnum(m_hDevice, GX_ENUM_BALANCE_RATIO_SELECTOR, GX_BALANCE_RATIO_SELECTOR_RED));
            IFR_GX_SET(GXSetFloat(m_hDevice, GX_FLOAT_BALANCE_RATIO, param.as_double()));
        } else if (name == "rgb_balance.g") {
            IFR_GX_SET(GXSetEnum(m_hDevice, GX_ENUM_BALANCE_RATIO_SELECTOR, GX_BALANCE_RATIO_SELECTOR_GREEN));
            IFR_GX_SET(GXSetFloat(m_hDevice, GX_FLOAT_BALANCE_RATIO, param.as_double()));
        } else if (name == "rgb_balance.b") {
            IFR_GX_SET(GXSetEnum(m_hDevice, GX_ENUM_BALANCE_RATIO_SELECTOR, GX_BALANCE_RATIO_SELECTOR_BLUE));
            IFR_GX_SET(GXSetFloat(m_hDevice, GX_FLOAT_BALANCE_RATIO, param.as_double()));
        } else if (name == "saturation") {
            IFR_GX_SET(GXSetInt(m_hDevice, GX_INT_SATURATION, param.as_int()));
        } else if (name == "saturation.enable") {
            IFR_GX_SET(GXSetEnum(m_hDevice, GX_ENUM_SATURATION_MODE, param.as_bool() ? GX_ENUM_SATURATION_ON : GX_ENUM_SATURATION_OFF));
        } else if (name == "gamma") {
            IFR_GX_SET(GXSetFloat(m_hDevice, GX_FLOAT_GAMMA, param.as_double()));
        } else if (name == "gamma.enable") {
            IFR_GX_SET(GXSetBool(m_hDevice, GX_BOOL_GAMMA_ENABLE, param.as_bool()));
        }
#undef IFR_GX_SET
    }

    rcl_interfaces::msg::SetParametersResult Camera::parametersCallback(const std::vector<rclcpp::Parameter> &parameters) {
        rcl_interfaces::msg::SetParametersResult result;
        result.successful = true;
        for (const auto &param: parameters) parameterCallback(param, result);
        return result;
    }

    void Camera::init_params() {
        //param_handler = std::make_shared<rclcpp::ParameterEventHandler>(this);


///初始化大恒相机参数
#define INIT_PARAM_GX(name, CMD, desc)                             \
    do {                                                           \
        if (IFR_GX_CHECK(declare_camera_setting<CMD>(name, desc))) \
            init_update(name);                                     \
    } while (0)
///初始化带有范围的参数
#define INIT_PARAM_RANGE(name, val, min, step, max, desc) \
    do {                                                  \
        rcl_interfaces::msg::ParameterDescriptor desc_{}; \
        desc_.description = desc;                         \
        add_param_range_desc(desc_, min, step, max);      \
        node_->declare_parameter(name, val, desc_);       \
        init_update(name);                                \
    } while (0)
///初始化简单参数
#define INIT_PARAM(name, val, desc)                       \
    do {                                                  \
        rcl_interfaces::msg::ParameterDescriptor desc_{}; \
        desc_.description = desc;                         \
        node_->declare_parameter(name, val, desc_);       \
        init_update(name);                                \
    } while (0)

        std::function<void(std::string)> init_update = [this](const std::string &name) {
            rcl_interfaces::msg::SetParametersResult result;
            result.successful = true;
            auto param = node_->get_parameter(name);
            parameterCallback(param, result);
            if (result.successful)
                RCLCPP_DEBUG(logger_, "Successfully initialized parameters: %s = %s",
                             name.c_str(), param.value_to_string().c_str());
            else
                RCLCPP_WARN(logger_, "Unable to initialize parameters: %s = %s, because: %s",
                            name.c_str(), param.value_to_string().c_str(), result.reason.c_str());
        };


        INIT_PARAM_GX("exposure_time", GX_FLOAT_EXPOSURE_TIME, "曝光时间(ns)");
        INIT_PARAM_GX("fps", GX_FLOAT_ACQUISITION_FRAME_RATE, "帧率(Hz) 小于等于0则不控制帧率");
        INIT_PARAM_RANGE("use_trigger", -1, -1, 1, 7, "使用外触发");
        INIT_PARAM_RANGE("cvtype", 0, 0, 1, 2, "转换方法 (NEIGHBOUR, ADAPTIVE, NEIGHBOUR3)");
        INIT_PARAM("flip", false, "是否翻转图像");
        if (GXSetEnum(m_hDevice, GX_ENUM_GAIN_SELECTOR, GX_GAIN_SELECTOR_ALL) == GX_STATUS_SUCCESS)
            INIT_PARAM_GX("analog_gain", GX_FLOAT_GAIN, "全通道增益");
        if (GXSetEnum(m_hDevice, GX_ENUM_GAIN_SELECTOR, GX_GAIN_SELECTOR_RED) == GX_STATUS_SUCCESS)
            INIT_PARAM_GX("rgb_gain.r", GX_FLOAT_GAIN, "红色通道增益");
        if (GXSetEnum(m_hDevice, GX_ENUM_GAIN_SELECTOR, GX_GAIN_SELECTOR_GREEN) == GX_STATUS_SUCCESS)
            INIT_PARAM_GX("rgb_gain.g", GX_FLOAT_GAIN, "绿色通道增益");
        if (GXSetEnum(m_hDevice, GX_ENUM_GAIN_SELECTOR, GX_GAIN_SELECTOR_BLUE) == GX_STATUS_SUCCESS)
            INIT_PARAM_GX("rgb_gain.b", GX_FLOAT_GAIN, "蓝色通道增益");

        if (GXSetEnum(m_hDevice, GX_ENUM_BALANCE_RATIO_SELECTOR, GX_BALANCE_RATIO_SELECTOR_RED) == GX_STATUS_SUCCESS)
            INIT_PARAM_GX("rgb_balance.r", GX_FLOAT_BALANCE_RATIO, "红色通道白平衡");
        if (GXSetEnum(m_hDevice, GX_ENUM_BALANCE_RATIO_SELECTOR, GX_BALANCE_RATIO_SELECTOR_GREEN) == GX_STATUS_SUCCESS)
            INIT_PARAM_GX("rgb_balance.g", GX_FLOAT_BALANCE_RATIO, "绿色通道白平衡");
        if (GXSetEnum(m_hDevice, GX_ENUM_BALANCE_RATIO_SELECTOR, GX_BALANCE_RATIO_SELECTOR_BLUE) == GX_STATUS_SUCCESS)
            INIT_PARAM_GX("rgb_balance.b", GX_FLOAT_BALANCE_RATIO, "蓝色通道白平衡");

        int64_t SATURATION_MODE;
        INIT_PARAM_GX("saturation", GX_INT_SATURATION, "对比度");
        if (GXGetEnum(m_hDevice, GX_ENUM_SATURATION_MODE, &SATURATION_MODE) == GX_STATUS_SUCCESS)
            INIT_PARAM("saturation.enable", static_cast<bool>(SATURATION_MODE), "是否开启对比度");

        bool GAMMA_ENABLE;
        INIT_PARAM_GX("gamma", GX_FLOAT_GAMMA, "Gamma");
        if (GXGetBool(m_hDevice, GX_BOOL_GAMMA_ENABLE, &GAMMA_ENABLE) == GX_STATUS_SUCCESS)
            INIT_PARAM("gamma.enable", GAMMA_ENABLE, "是否开启Gamma");

        // Add callback to the set parameter event
        params_callback_handle_ = node_->add_on_set_parameters_callback(std::bind(&Camera::parametersCallback, this, std::placeholders::_1));


#undef INIT_PARAM_AUTO_RANGE
#undef INIT_PARAM_RANGE
#undef INIT_PARAM
    }


}// namespace daheng_camera