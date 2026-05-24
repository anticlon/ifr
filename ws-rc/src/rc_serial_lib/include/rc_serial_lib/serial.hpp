/// 版权所有: 北方工业大学 IFR 实验室 DreamTeam 战队感知组
/// Copyright: North China University of Technology IFR Laboratory DreamTeam Perception Group
/// 网站(Website): https://github.com/ifr-cv
/// 创建者(Creator): yuanlu <2573580691@qq.com>
#ifndef IFR_ROS2_RC24__PACKAGE_RC_SERIAL_LIB__SERIAL__HPP
#define IFR_ROS2_RC24__PACKAGE_RC_SERIAL_LIB__SERIAL__HPP
#include "serial/serial.h"
#include <iomanip>
#include <rcl_interfaces/msg/detail/parameter_descriptor__struct.hpp>
#include <rclcpp/node.hpp>
#include <std_msgs/msg/detail/string__struct.hpp>
#include <string>
namespace rc_serial_lib {
    template<class ReceiveT, bool has_head = true>
    class SerialReader;
    template<class HeadT>
    class SwitchHeadReader;
    class SerialPort {
        template<class ReceiveT, bool has_head>
        friend class SerialReader;
        template<class HeadT>
        friend class SwitchHeadReader;
        rclcpp::Node *node;
        serial::Serial *serial = nullptr;// 串口
        int read_fail_time = 0;
        int read_reopen_time = 0;
        static constexpr const auto read_fail_threshold = 2;
        static constexpr const auto read_reopen_threshold = 10;
        void *continue_reader = nullptr;
        std::thread read_thread;
        bool has_read_thread = false;
        std::mutex mtx_read_thread;
        int send_fail_time = 0;

        bool no_get_no_send = false;//是否开启: 未接到数据就不发送数据
        rclcpp::Time lst_get_time;  //在上述启用时有效: 上次收到数据的时间


        template<class T, class Min, class Max>
        void declare_parameter_r(std::string name, const T &t, const Min &min_t, const Max &max_t) {
            rcl_interfaces::msg::ParameterDescriptor desc;
            rcl_interfaces::msg::IntegerRange range;
            range.from_value = static_cast<int64_t>(min_t), range.to_value = static_cast<int64_t>(max_t);
            desc.integer_range.push_back(range);
            node->declare_parameter(name, t, desc);
        }

    public:
        explicit SerialPort(rclcpp::Node *node) : node(node) {

            node->declare_parameter("port", "/dev/ttyTHS0");
            declare_parameter_r("baudrate", 115200, 1, 115200);
            declare_parameter_r("timeout", 500, 0, 10 * 1000);
            declare_parameter_r("bytesize", 8, serial::fivebits, serial::eightbits);
            declare_parameter_r("parity", 0, serial::parity_none, serial::parity_space);
            declare_parameter_r("stopbits", 1, serial::stopbits_one, serial::stopbits_one_point_five);
            declare_parameter_r("flowcontrol", 0, serial::flowcontrol_none, serial::flowcontrol_hardware);
            node->declare_parameter<bool>("no_get_no_send", false);
            lst_get_time = node->now();
            open();
        }

        virtual ~SerialPort() {
            close();
        }


        void open() {
            close();
            std::string port = node->get_parameter("port").as_string();
            int64_t baudrate = node->get_parameter("baudrate").as_int();
            int64_t timeout = node->get_parameter("timeout").as_int();
            int64_t bytesize = node->get_parameter("bytesize").as_int();
            int64_t parity = node->get_parameter("parity").as_int();
            int64_t stopbits = node->get_parameter("stopbits").as_int();
            int64_t flowcontrol = node->get_parameter("flowcontrol").as_int();

            no_get_no_send = node->get_parameter("no_get_no_send").as_bool();
            RCLCPP_INFO(node->get_logger(), "no receive no send(no_get_no_send): %c", no_get_no_send ? 'T' : 'F');

            RCLCPP_INFO_STREAM(node->get_logger(), "port = " << port);
            try {
                serial = new serial::Serial(
                        port,
                        baudrate,
                        serial::Timeout::simpleTimeout(timeout),
                        static_cast<serial::bytesize_t>(bytesize),
                        static_cast<serial::parity_t>(parity),
                        static_cast<serial::stopbits_t>(stopbits),
                        static_cast<serial::flowcontrol_t>(flowcontrol));
                RCLCPP_DEBUG_STREAM(node->get_logger(), "port = " << serial->getPort());
                RCLCPP_DEBUG_STREAM(node->get_logger(), "baudrate = " << serial->getBaudrate());
                RCLCPP_DEBUG_STREAM(node->get_logger(), "bytesize = " << serial->getBytesize());
                RCLCPP_DEBUG_STREAM(node->get_logger(), "parity = " << serial->getParity());
                RCLCPP_DEBUG_STREAM(node->get_logger(), "stopbits = " << serial->getStopbits());
                RCLCPP_DEBUG_STREAM(node->get_logger(), "flowcontrol = " << serial->getFlowcontrol());
                if (serial->isOpen())
                    RCLCPP_INFO_STREAM(node->get_logger(), "Serial port turned on successfully: " << port);
                else {
                    RCLCPP_FATAL_STREAM(node->get_logger(), "Can not open serial port: " << port);
                    exit(-1);
                }
            } catch (std::exception &e) {
                RCLCPP_ERROR_STREAM(node->get_logger(), "Can not open serial port: " << port << ", err = " << e.what());
                exit(-1);
            }
        }

        void close() {
            if (serial != nullptr) {
                serial->close();
                RCLCPP_INFO_STREAM(node->get_logger(), "Serial port turned off successfully: " << serial->getPort());
            }
            serial = nullptr;
        }

        ///@return 返回是否要 ** 中断 **
        inline bool writeByte(const uint8_t *const buffer, const size_t length) {
            if (serial) {
                if (no_get_no_send && (node->now() - lst_get_time).seconds() > 2) {
                    RCLCPP_WARN_THROTTLE(node->get_logger(), *node->get_clock(), 2e3, "No serial port data is received, stop sending. Wait for the 控制组 to restart and send again");
                    return true;
                }
                try {
                    auto len = serial->write(buffer, length);
                    send_fail_time = 0;
                    return len != length;
                } catch (std::exception &e) {
                    if (++send_fail_time > 20) open();
                    RCLCPP_ERROR(node->get_logger(), "Can not write: %s", e.what());
                    if (!serial->isOpen()) {
                        RCLCPP_WARN(node->get_logger(), "Serial port is not turned on, attempting to turn it on.");
                        open();
                    }
                }
            } else {
                RCLCPP_WARN_THROTTLE(node->get_logger(), *node->get_clock(), 1e4, "Serial port not opened! attempting to open.");
                open();
            }
            return true;
        }

        /// @brief 输出数据
        /// @param data 待写出的数据
        ///@return 返回是否要 ** 中断 **
        template<class SendT>
        inline bool writeData(const SendT &data) {
            return writeByte(reinterpret_cast<const uint8_t *>(&data), sizeof(SendT));
        }

        /// @brief 将一个对象转换为 hex 字符串
        /// @param t 对象
        /// @param space 分隔符(设为\0为空)
        /// @return 字符串
        template<char space = ' ', class T = void>
        static inline auto toHex(const T &t) {
            const uint8_t *data = reinterpret_cast<const uint8_t *>(&t);
            std::ostringstream oss;
            for (size_t i = 0; i < sizeof(T); i++) {
                if constexpr (bool(space)) {
                    if (i) oss << ' ';
                }
                oss << std::setw(2) << std::setfill('0') << std::hex << static_cast<int>(*(data + i));
            }
            return oss.str();
        }

        ///@return 是否成功读取
        inline bool readByte(uint8_t *buffer, const size_t need) {
            size_t readed = 0;
            while (rclcpp::ok() && serial) {
                try {
                    readed += serial->read(buffer, need - readed);
                    read_fail_time = read_reopen_time = 0;
                } catch (std::exception &e) {
                    RCLCPP_ERROR(node->get_logger(), "Can not read: %s", e.what());
                    if (++read_fail_time > read_fail_threshold) {
                        if (++read_reopen_time > read_reopen_threshold) {
                            RCLCPP_WARN(node->get_logger(), "Fail to reopen serial port, exit.");
                            throw e;
                        }
                        RCLCPP_WARN(node->get_logger(), "Serial port has too many errors, attempting to restart");
                        read_fail_time = 0;
                        open();
                    } else if (!serial->isOpen()) {
                        RCLCPP_WARN(node->get_logger(), "Serial port is not turned on, attempting to turn it on.");
                        open();
                    }
                    return false;
                }
                if (readed < need) {
                    buffer += readed;
                    RCLCPP_WARN_STREAM_THROTTLE(node->get_logger(), *node->get_clock(), 1e4, "Read " << readed << "/" << need << " bytes");
                } else {
                    if (no_get_no_send) lst_get_time = node->now();
                    return true;
                }
            }
            if (!serial) {
                RCLCPP_WARN_THROTTLE(node->get_logger(), *node->get_clock(), 1e4, "Serial port not opened! attempting to open.");
                open();
            }
            return false;
        }
    };

    template<class ReceiveT>
    class SerialReader<ReceiveT, false> {
        SerialPort *node;

    public:
        std_msgs::msg::String raw;

    private:
        // static_assert(std::disjunction<
        //                       std::is_invocable_r<bool, decltype(&ReceiveT::check), ReceiveT &>,     // 检测非const的check函数，返回bool
        //                       std::is_invocable_r<bool, decltype(&ReceiveT::check), const ReceiveT &>// 检测const的check函数，返回bool
        //                       >::value,
        //               "Type T must have a member function bool check() const");

        template<class T>
        inline T *ptr() {
            return reinterpret_cast<T *>(raw.data.data());
        }

    public:
        SerialReader(SerialPort *node) : node(node) {
            raw.data.resize(sizeof(ReceiveT));
        }
        SerialReader(const SerialReader &other) = delete;
        SerialReader &operator=(const SerialReader &other) = delete;
        SerialReader(SerialReader &&other) = delete;
        SerialReader &operator=(SerialReader &&other) = delete;

    public:
        ///@brief 读取一次数据
        ///@details 如果需要连续读取(无论是否跨reader), 如果任意读取出现nullptr都需要放弃读取
        ///@details 出现nullptr的情况: 串口失效, 校验失败
        ///@return 如果成功读取, 则为数据指针; 否则为nullptr
        const ReceiveT *read() {
            if (!node->readByte(ptr<uint8_t>(), sizeof(ReceiveT))) {//读取完整数据
                node->continue_reader = nullptr;
                return nullptr;
            }
            auto data = ptr<ReceiveT>();
            if (!data->check()) {//校验失败
                RCLCPP_WARN_STREAM_THROTTLE(node->node->get_logger(), *node->node->get_clock(), 1e2,
                                            "Invalid check: " << SerialPort::toHex(*ptr<ReceiveT>()));
                node->continue_reader = nullptr;
                return nullptr;
            }
            node->continue_reader = nullptr;
            return data;
        }
        ///@brief 读取一次数据
        ///@details 如果需要连续读取(无论是否跨reader), 如果任意读取出现nullptr都需要放弃读取
        ///@details 出现nullptr的情况: 串口失效, 校验失败
        ///@return 如果成功读取, 则为数据指针; 否则为nullptr
        template<class T>
        const ReceiveT *read(T check) {
            if (!node->readByte(ptr<uint8_t>(), sizeof(ReceiveT))) {//读取完整数据
                node->continue_reader = nullptr;
                return nullptr;
            }
            auto data = ptr<ReceiveT>();
            if (!data->check(check)) {//校验失败
                RCLCPP_WARN_STREAM_THROTTLE(node->node->get_logger(), *node->node->get_clock(), 1e2,
                                            "Invalid check: " << SerialPort::toHex(*ptr<ReceiveT>()));
                node->continue_reader = nullptr;
                return nullptr;
            }
            node->continue_reader = nullptr;
            return data;
        }
    };

    template<class ReceiveT>
    class SerialReader<ReceiveT, true> {
        static const constexpr auto RECEIVE_HEAD = ReceiveT::HEAD;
        using RECEIVE_HEAD_T = std::remove_cv_t<decltype(RECEIVE_HEAD)>;

        SerialPort *node;

    public:
        std_msgs::msg::String raw;

    private:
        // static_assert(std::disjunction<
        //                       std::is_invocable_r<bool, decltype(&ReceiveT::check), ReceiveT &>,     // 检测非const的check函数，返回bool
        //                       std::is_invocable_r<bool, decltype(&ReceiveT::check), const ReceiveT &>// 检测const的check函数，返回bool
        //                       >::value,
        //               "Type T must have a member function bool check() const");

        template<class T>
        inline T *ptr() {
            return reinterpret_cast<T *>(raw.data.data());
        }

        bool ok = true;

    public:
        SerialReader(SerialPort *node) : node(node) {
            raw.data.resize(sizeof(ReceiveT));
        }
        SerialReader(const SerialReader &other) = delete;
        SerialReader &operator=(const SerialReader &other) = delete;
        SerialReader(SerialReader &&other) = delete;
        SerialReader &operator=(SerialReader &&other) = delete;

        ~SerialReader() { ok = false; }

    public:
        ///@brief 读取一次数据
        ///@details 如果需要连续读取(无论是否跨reader), 如果任意读取出现nullptr都需要放弃读取
        ///@details 出现nullptr的情况: 串口失效, 校验失败
        ///@return 如果成功读取, 则为数据指针; 否则为nullptr
        const ReceiveT *read(bool readed_head = false) {
            auto *receives = ptr<uint8_t>();
            bool read_full = true;
            if (readed_head) {/// 已经由外部读取到包头
                *reinterpret_cast<RECEIVE_HEAD_T *>(receives) = RECEIVE_HEAD;
                if (!node->readByte(receives + sizeof(RECEIVE_HEAD_T), sizeof(ReceiveT) - sizeof(RECEIVE_HEAD_T))) {//读取除包头外完整数据
                    node->continue_reader = nullptr;
                    return nullptr;
                }
                read_full = false;
            } else if (node->continue_reader) {// 在残帧中寻找头并补齐后续数据
                for (size_t i = 1; i <= sizeof(ReceiveT) - sizeof(RECEIVE_HEAD_T); i++) {
                    if (*reinterpret_cast<RECEIVE_HEAD_T *>(receives + i) == RECEIVE_HEAD) {
                        memmove(receives, receives + i, sizeof(ReceiveT) - i);
                        if (!node->readByte(receives + sizeof(ReceiveT) - i, i)) {
                            node->continue_reader = nullptr;
                            return nullptr;
                        }
                        read_full = false;
                        break;
                    }
                }
            }
            if (read_full) {
                if (!node->readByte(receives, sizeof(ReceiveT))) {//读取完整数据
                    node->continue_reader = nullptr;
                    return nullptr;
                }
            }
            auto &head = *reinterpret_cast<RECEIVE_HEAD_T *>(receives);
            if (head != RECEIVE_HEAD) {//头检查失败
                RCLCPP_WARN_STREAM_THROTTLE(node->node->get_logger(), *node->node->get_clock(), 1e3,
                                            "Invalid header: " << SerialPort::toHex(head) << ", need: " << SerialPort::toHex(RECEIVE_HEAD));
                node->continue_reader = this;
                return nullptr;
            }
            auto data = ptr<ReceiveT>();
            if (!data->check()) {//校验失败
                RCLCPP_WARN_STREAM_THROTTLE(node->node->get_logger(), *node->node->get_clock(), 1e2,
                                            "Invalid check: " << SerialPort::toHex(*ptr<ReceiveT>()));
                node->continue_reader = this;
                return nullptr;
            }
            node->continue_reader = nullptr;
            return data;
        }

        ///@brief 注册读取线程, 将会循环读取数据包并在成功时调用func
        ///@details 一个node只能有一个读取线程, 在整个node周期只能调用任意SerialReader的loop_read一次
        void loop_read(std::function<void(const ReceiveT &data)> func) {
            std::lock_guard lock(node->mtx_read_thread);
            if (node->has_read_thread) {
                RCLCPP_FATAL(node->node->get_logger(), "Repeated registration of read thread, please check the code logic.");
                throw std::runtime_error(std::string("[") + node->node->get_name() + "] Repeated registration of loop_read");
            }
            node->has_read_thread = true;
            node->read_thread = std::thread([this, func]() {
                while (rclcpp::ok() && ok) {
                    auto ptr = read();
                    if (ptr) func(*ptr);
                }
            });
        }
    };
    /// @brief 依据包头切换的串口
    template<class HeadT>
    class SwitchHeadReader {
        SwitchHeadReader(const SwitchHeadReader &other) = delete;
        SwitchHeadReader &operator=(const SwitchHeadReader &other) = delete;
        SwitchHeadReader(SwitchHeadReader &&other) = delete;
        SwitchHeadReader &operator=(SwitchHeadReader &&other) = delete;
        SerialPort *node;
        std::string raw;
        std::unordered_map<HeadT, std::function<bool()>> readers;
        bool ok = true;

    public:
        virtual ~SwitchHeadReader() { ok = false; }
        SwitchHeadReader(SerialPort *node) : node(node) {
            raw.resize(sizeof(HeadT));
        }


        template<class ReceiveT>
        void addSwitch(std::shared_ptr<SerialReader<ReceiveT, true>> reader,
                       std::function<void(const ReceiveT &)> callback) {
            static constexpr const HeadT head = ReceiveT::HEAD;
            readers[head] = [reader, callback]() {
                auto ptr = reader->read(false);
                if (ptr) callback(*ptr);
                return !!ptr;
            };
            RCLCPP_INFO_STREAM(node->node->get_logger(), "[SwitchHeadReader] add switch: " << SerialPort::toHex(head));
        }
        void read() {
            auto head = node->readByte(reinterpret_cast<uint8_t *>(raw.data()), sizeof(HeadT));
            if (readers.count(head)) {
                readers[head]();
            } else {
                RCLCPP_ERROR_STREAM(node->node->get_logger(), "[SwitchHeadReader] Failed read: Unknown HEAD: " << SerialPort::toHex(reinterpret_cast<HeadT *>(raw.data())));
            }
        }
        ///@brief 注册读取线程, 将会循环读取数据包并在成功时调用func
        ///@details 一个node只能有一个读取线程, 在整个node周期只能调用任意SerialReader的loop_read一次
        void loop_read() {
            std::lock_guard lock(node->mtx_read_thread);
            if (node->has_read_thread) {
                RCLCPP_FATAL(node->node->get_logger(), "Repeated registration of read thread, please check the code logic.");
                throw std::runtime_error(std::string("[") + node->node->get_name() + "] Repeated registration of loop_read");
            }
            node->has_read_thread = true;
            node->read_thread = std::thread([this]() {
                while (rclcpp::ok() && ok) {
                    read();
                }
            });
        }
    };

}// namespace rc_serial_lib
#endif// IFR_ROS2_RC24__PACKAGE_RC_SERIAL_LIB__SERIAL__HPP
