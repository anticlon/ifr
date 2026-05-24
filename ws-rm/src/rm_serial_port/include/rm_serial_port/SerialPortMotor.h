#ifndef IFR_ROS2_CV__PACKAGE_RM_SERIAL_PORT__SERIALPORTMOTOR__H
#define IFR_ROS2_CV__PACKAGE_RM_SERIAL_PORT__SERIALPORTMOTOR__H
#include "BuffTargetCalc.h"
#include "SerialPort.h"
#include "TargetCalc.h"
#include "packet.h"
#include <atomic>
#include <chrono>
#include <geometry_msgs/msg/detail/pose_stamped__struct.hpp>
#include <geometry_msgs/msg/quaternion.hpp>
#include <ifr_interface/msg/team.hpp>
#include <message_filters/subscriber.h>
#include <mutex>
#include <rclcpp/node.hpp>
#include <rclcpp/node_options.hpp>
#include <rclcpp/publisher.hpp>
#include <rclcpp/subscription.hpp>
#include <rm_interface/msg/aim_type.hpp>
#include <rm_interface/msg/detail/buff_data__struct.hpp>
#include <rm_interface/msg/detail/rm_direct_armor__struct.hpp>
#include <rm_interface/msg/detail/rm_target__struct.hpp>
#include <rm_interface/msg/detail/serial_control__struct.hpp>
#include <rm_interface/msg/detail/serial_imu_data__struct.hpp>
#include <rm_interface/msg/rm_direct_armor_trans.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/detail/bool__struct.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <tf2/LinearMath/Matrix3x3.h>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2/LinearMath/Transform.h>
#include <tf2/LinearMath/Vector3.h>
#include <tf2/convert.h>
#include <tf2/transform_datatypes.h>
#include <tf2_ros/buffer.h>
#include <tf2_ros/message_filter.h>
#include <tf2_ros/transform_broadcaster.h>
#include <tf2_ros/transform_listener.h>
#include <visualization_msgs/msg/detail/marker__struct.hpp>
namespace rm_serial_port {
    class SerialPortMotor : public rclcpp::Node {
    private:
        SerialPort serial;       /// 串口管理
        utils::TargetCalc tc;    /// 装甲板目标计算器
        utils::BuffTargetCalc bc;/// 神符目标计算器
        packet::MotorControl mc; /// 移动控制数据包

        tf2::Quaternion imu_pose = tf2::Quaternion::getIdentity();/// 陀螺仪

    private:
        // 通信

        ifr_interface::msg::Team msg_team;///< 队伍数据
        rclcpp::Publisher<decltype(msg_team)>::SharedPtr pub_team;

        rm_interface::msg::AimType msg_aim_type;///< 自瞄类型
        rclcpp::Publisher<decltype(msg_aim_type)>::SharedPtr pub_aim_type;

        std_msgs::msg::Bool msg_use_forecast;///< 预测数据
        rclcpp::Publisher<decltype(msg_use_forecast)>::SharedPtr pub_use_forecast;

        int force_flush_time;///< 强制刷新一次标志位的最大时间
        rclcpp::TimerBase::SharedPtr timer_force_flush;
        rclcpp::Time last_flush_time;

        rclcpp::Client<std_srvs::srv::Trigger>::SharedPtr reset_tracker_srv_;///< 刷新自瞄客户端
        std::atomic_bool reset_tracker_srv_busy_;
        rclcpp::Time reset_tracker_srv_last_time_;

        rclcpp::TimerBase::SharedPtr timer_cam_transform;
        geometry_msgs::msg::TransformStamped msg_cam_transform;///< 相机坐标系转换
        std::unique_ptr<tf2_ros::TransformBroadcaster> pub_cam_transform;
        // rclcpp::Subscription<rm_interface::msg::RmDirectArmor>::SharedPtr sub_direct_armor;

        rclcpp::Subscription<rm_interface::msg::RmTarget>::SharedPtr sub_target;///< 装甲板攻击目标
        rclcpp::Subscription<rm_interface::msg::BuffData>::SharedPtr sub_buff_target;///< 神符攻击目标

        // 目标数据缓存
        rm_interface::msg::BuffData::SharedPtr latest_buff_data;
        rm_interface::msg::RmTarget::SharedPtr latest_armor_data;
        std::mutex target_data_mtx;

        rm_interface::msg::SerialControl msg_serial_send;///< 串口数据
        rclcpp::Publisher<decltype(msg_serial_send)>::SharedPtr pub_serial_send;

        rm_interface::msg::SerialImuData msg_serial_receive;///< 串口数据
        rclcpp::Publisher<decltype(msg_serial_receive)>::SharedPtr pub_serial_receive;

        // 当前aim_type状态
        std::atomic<uint8_t> current_aim_type_{0}; // 0: Armor, 1: Power, 2: Auto

        void readData(const packet::IMU_Data &data);
        void sendArmorTargetData(const rm_interface::msg::RmTarget::SharedPtr data);
        void sendBuffData(const rm_interface::msg::BuffData::SharedPtr data);

        // 根据aim_type选择并发送目标
        void selectAndSendTarget();
        void sendArmorTarget(const rm_interface::msg::RmTarget::SharedPtr &data);
        void sendBuffTarget(const rm_interface::msg::BuffData::SharedPtr &data);

        void needToFlash();///< 自瞄刷新客户端发送数据

        void flushFlags();///< 手动发送一次各标志位(aim_type, team, use_forecast, ...)

    public:
        SerialPortMotor(const rclcpp::NodeOptions &opt = rclcpp::NodeOptions());
    };
}// namespace rm_serial_port
#endif// IFR_ROS2_CV__PACKAGE_RM_SERIAL_PORT__SERIALPORTMOTOR__H
