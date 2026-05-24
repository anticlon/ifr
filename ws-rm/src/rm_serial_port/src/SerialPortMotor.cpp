#include "rm_serial_port/SerialPortMotor.h"
#include "ifr_common/defs.h"
#include "rm_serial_port/SerialPort.h"
#include "rm_serial_port/packet.h"
#include <chrono>
#include <cstdint>
#include <geometry_msgs/msg/detail/point__struct.hpp>
#include <geometry_msgs/msg/detail/point_stamped__struct.hpp>
#include <geometry_msgs/msg/detail/vector3_stamped__struct.hpp>
#include <ifr_common/defs.h>
#include <mutex>
#include <rclcpp/logging.hpp>
#include <rclcpp/qos.hpp>
#include <rclcpp/timer.hpp>
#include <rm_interface/msg/detail/rm_target__struct.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <tf2/LinearMath/Matrix3x3.h>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2/LinearMath/Transform.h>
#include <tf2/LinearMath/Vector3.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.h>
#include <tf2_ros/create_timer_ros.h>

namespace rm_serial_port {

    SerialPortMotor::SerialPortMotor(const rclcpp::NodeOptions &options)
        : rclcpp::Node("serial_motor", options), serial(this), tc(this), bc(this) {
        RCLCPP_INFO(this->get_logger(), "SerialPort is starting...");

        // Create Publisher
        pub_team = this->create_publisher<decltype(msg_team)>("/rm/self_team", 10);
        pub_use_forecast = this->create_publisher<decltype(msg_use_forecast)>("/serial/use_forecast", rclcpp::SensorDataQoS());
        pub_serial_send = this->create_publisher<decltype(msg_serial_send)>("/serial/send", rclcpp::SensorDataQoS());
        pub_serial_receive = this->create_publisher<decltype(msg_serial_receive)>("/serial/revice", rclcpp::SensorDataQoS());
        pub_aim_type = this->create_publisher<decltype(msg_aim_type)>("/rm/aim_type", 10);

        // 创建服务
        reset_tracker_srv_ = this->create_client<std_srvs::srv::Trigger>("/rm/tracker/reset");


        // 监听攻击目标 - 装甲板目标
        sub_target = this->create_subscription<rm_interface::msg::RmTarget>(
                "/rm/tracker/target", rclcpp::SensorDataQoS(),
                std::bind(&SerialPortMotor::sendArmorTargetData, this, std::placeholders::_1));

        // 监听攻击目标 - 神符目标
        sub_buff_target = this->create_subscription<rm_interface::msg::BuffData>(
                "/rm/buff/predictData", rclcpp::SensorDataQoS(),
                std::bind(&SerialPortMotor::sendBuffData, this, std::placeholders::_1));


        //陀螺仪数据广播
        msg_cam_transform.header.frame_id = "odom";
        msg_cam_transform.child_frame_id = "gimbal_middle_link";
        pub_cam_transform = std::make_unique<tf2_ros::TransformBroadcaster>(*this);
        // timer_cam_transform = this->create_wall_timer(std::chrono::milliseconds(10), [this]() {
        //     pub_cam_transform->sendTransform(msg_cam_transform);
        // });

        msg_aim_type.type = uint8_t(bool(this->declare_parameter<int>("default_aim_type", 0)));
        msg_team.team = uint8_t(bool(this->declare_parameter<int>("default_team", 0)));
        msg_use_forecast.data = uint8_t(bool(this->declare_parameter<bool>("default_use_forecast", true)));

        RCLCPP_INFO_STREAM(this->get_logger(), "defaults: aim_type: " << msg_aim_type.type << ", team: " << msg_team.team << ", use_forecast: " << msg_use_forecast.data);

        serial.setReader<packet::IMU_Data>(std::bind(&SerialPortMotor::readData, this, std::placeholders::_1));


        force_flush_time = this->declare_parameter<int>("force_flush_time", int(5e3));
        if (force_flush_time > 0) {
            last_flush_time = this->now();
            timer_force_flush = this->create_wall_timer(std::chrono::milliseconds(force_flush_time), std::bind(&SerialPortMotor::flushFlags, this));
            RCLCPP_INFO_STREAM(this->get_logger(), "force_flush_time: " << force_flush_time);
        }


        RCLCPP_INFO(this->get_logger(), "SerialPort successfully started!");
    }

    void SerialPortMotor::flushFlags() {
        const auto now = this->now();
        if (force_flush_time > 0 && (now - last_flush_time) < std::chrono::milliseconds(force_flush_time)) return;
        if (pub_aim_type) pub_aim_type->publish(msg_aim_type);
        if (pub_team) pub_team->publish(msg_team);
        if (pub_use_forecast) pub_use_forecast->publish(msg_use_forecast);
        last_flush_time = now;
    }

    void SerialPortMotor::needToFlash() {
        if (reset_tracker_srv_busy_.exchange(true)) return;// 上一次刷新未完成
        const auto now = this->now();
        if (now - reset_tracker_srv_last_time_ < std::chrono::milliseconds(200)) return;// 200ms内不重复刷新
        reset_tracker_srv_last_time_ = std::move(now);

        //RCLCPP_INFO(this->get_logger(), "请求刷新自瞄");
        auto request = std::make_shared<std_srvs::srv::Trigger::Request>();

        reset_tracker_srv_->async_send_request(request, [this, now](rclcpp::Client<std_srvs::srv::Trigger>::SharedFuture future) {
            reset_tracker_srv_busy_ = false;
            if (!rclcpp::ok()) return;
            const auto ftime = static_cast<int>((this->now() - now).seconds() * 1e3);
            try {
                auto response = future.get();
                RCLCPP_INFO_STREAM_THROTTLE(this->get_logger(), *this->get_clock(), 1e3, (response->success ? "Success" : "Failed") << " To Flash Aim, time=" << ftime << "ms");
            } catch (const std::exception &e) {
                RCLCPP_ERROR_STREAM_THROTTLE(this->get_logger(), *this->get_clock(), 1e3, "Failed to call flash aim service: " << e.what());
            }
        });
    }

    void SerialPortMotor::sendArmorTargetData(const rm_interface::msg::RmTarget::SharedPtr data) {
        uint8_t aim_type = current_aim_type_.load();
        if (aim_type != 0) return;
        sendArmorTarget(data);
    }

    void SerialPortMotor::sendArmorTarget(const rm_interface::msg::RmTarget::SharedPtr &data) {
        if (data->has_target) {
            auto at = tc.getArmor(data);
            mc.set(at.can_attack, at.move_x, at.move_y);
        } else {
            mc.set(false, 0, 0);
        }
        auto now = this->now();
        const auto time = (now - data->receive_time).seconds() * 1e3;
        mc.finish(data->has_target, time);
        serial.writeData(mc);
        serial.serial_->flushOutput();
        mc.toRos(msg_serial_send);
        msg_serial_send.delay = time;
        pub_serial_send->publish(msg_serial_send);
        RCLCPP_INFO_STREAM_THROTTLE(
                this->get_logger(), *this->get_clock(), 5000,
                "Send Armor: [ "
                        << "camera = " << (msg_serial_send.gun_yaw)
                        << ", " << (msg_serial_send.gun_pitch)
                        << "; G = " << (msg_serial_send.gyro)
                        << ", S = " << (msg_serial_send.scan)
                        << ", A = " << (msg_serial_send.can_attack)
                        << ", D = " << (msg_serial_send.distance)
                        << " ] ");
    }

    void SerialPortMotor::sendBuffData(const rm_interface::msg::BuffData::SharedPtr data) {
        uint8_t aim_type = current_aim_type_.load();
        if (aim_type != 1) return;
        sendBuffTarget(data);
    }

    void SerialPortMotor::sendBuffTarget(const rm_interface::msg::BuffData::SharedPtr &data) {
        if (data->valid_pnp) {
            if (bc.addCenterPos(data)) {
                return;
            }
        }
        if (data->has_target) {
            auto at = bc.getBuff(data);

            mc.set(at.can_attack, at.move_x, at.move_y);
        } else {
            mc.set(false, 0, 0);
        }
        auto now = this->now();
        const auto time = (now - data->header.stamp).seconds() * 1e3;
        mc.finish(data->has_target, time);
        serial.writeData(mc);
        serial.serial_->flushOutput();

        mc.toRos(msg_serial_send);
        msg_serial_send.delay = time;
        pub_serial_send->publish(msg_serial_send);

        RCLCPP_INFO_STREAM_THROTTLE(this->get_logger(), *this->get_clock(), 5000,
                                    "Send Buff: [ "
                                            << "camera = " << (msg_serial_send.gun_yaw)
                                            << ", " << (msg_serial_send.gun_pitch)
                                            << "; G = " << (msg_serial_send.gyro)
                                            << ", S = " << (msg_serial_send.scan)
                                            << ", A = " << (msg_serial_send.can_attack)
                                            << ", D = " << (msg_serial_send.distance)
                                            << " ] ");
    }

    void SerialPortMotor::selectAndSendTarget() {
        uint8_t aim_type = current_aim_type_.load();
        rm_interface::msg::BuffData::SharedPtr buff_data_copy;
        rm_interface::msg::RmTarget::SharedPtr armor_data_copy;

        {
            std::lock_guard<std::mutex> lock(target_data_mtx);
            buff_data_copy = latest_buff_data;
            armor_data_copy = latest_armor_data;
        }

        if (aim_type == 0) {
            // Armor模式: 使用装甲板目标
            if (armor_data_copy) {
                sendArmorTarget(armor_data_copy);
            }
        } else if (aim_type == 1) {
            // Power模式: 使用神符目标
            if (buff_data_copy) {
                sendBuffTarget(buff_data_copy);
            }
        } else {
            // Auto模式: 神符优先
            if (buff_data_copy && buff_data_copy->has_target) {
                sendBuffTarget(buff_data_copy);
            } else if (armor_data_copy) {
                sendArmorTarget(armor_data_copy);
            }
        }
    }

    void SerialPortMotor::readData(const packet::IMU_Data &data) {
        static constexpr const auto d2r = M_PI / 180;
        msg_serial_receive.header.stamp = this->now();
        data.toRos(msg_serial_receive);

        switch (static_cast<packet::IMU_Data::Type>(data.imu_type)) {
            case packet::IMU_Data::Type::Abt: {
                //  imu_pose.setRPY(data.getRoll() * d2r, data.getPitch() * d2r, data.getYaw() * d2r);/// 艾博特坐标系2
                tf2::Quaternion q;
                q.setRPY(0, data.getPitch() * d2r, data.getYaw() * d2r);// Roll轴可忽略
                msg_cam_transform.transform.rotation = tf2::toMsg(q);
                break;
            }
            case packet::IMU_Data::Type::Lxs: {
                tf2::Quaternion q;
                q.setRPY(0, data.getPitch() * d2r, data.getYaw() * d2r);// Roll轴可忽略
                msg_cam_transform.transform.rotation = tf2::toMsg(q);
                break;
            }
            default:
                RCLCPP_ERROR_STREAM_THROTTLE(this->get_logger(), *this->get_clock(), 1e3,
                                             "Unknown IMU data type: " << int(data.imu_type));
                break;
        }

        // msg_cam_transform.transform.rotation.set__x(imu_pose.x())
        //         .set__y(imu_pose.y())
        //         .set__z(imu_pose.z())
        //         .set__w(imu_pose.w());
        msg_cam_transform.header.stamp = this->now();
        pub_cam_transform->sendTransform(msg_cam_transform);

        // 更新aim_type并触发目标切换检查
        uint8_t prev_aim_type = current_aim_type_.exchange(data.aim_type);
        if (prev_aim_type != data.aim_type) {
            RCLCPP_INFO(this->get_logger(), "Aim type changed: %d -> %d", prev_aim_type, data.aim_type);
        }

        msg_aim_type.set__type(data.aim_type);
        msg_team.set__team(static_cast<uint8_t>(data.is_red ? ifr_interface::defs::Team::RED : ifr_interface::defs::Team::BLUE));
        msg_use_forecast.set__data(data.use_forecast);

        if (pub_aim_type) pub_aim_type->publish(msg_aim_type);
        if (pub_team) pub_team->publish(msg_team);
        if (pub_use_forecast) pub_use_forecast->publish(msg_use_forecast);
        if (pub_serial_receive) pub_serial_receive->publish(msg_serial_receive);
        if (data.need_flash) needToFlash();
        last_flush_time = this->now();

        RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 5e3, "receive: [%f %f %f], t=%c p=%c a=%d",
                             data.getYaw(), data.getPitch(), data.getRoll(),
                             data.is_red ? 'R' : 'B', data.use_forecast ? 'f' : 'd', data.aim_type);
    }
}// namespace rm_serial_port


// Register node as a component
#include "rclcpp_components/register_node_macro.hpp"
RCLCPP_COMPONENTS_REGISTER_NODE(rm_serial_port::SerialPortMotor)
