#include "rm_serial_port/BuffTargetCalc.h"
#include <cmath>
#include <cstddef>
#include <geometry_msgs/msg/detail/point__struct.hpp>
#include <geometry_msgs/msg/detail/point_stamped__struct.hpp>
#include <geometry_msgs/msg/detail/pose_stamped__struct.hpp>
#include <opencv2/core/types.hpp>
#include <rclcpp/logger.hpp>
#include <rclcpp/logging.hpp>
#include <tf2_geometry_msgs/tf2_geometry_msgs.h>
#include <tf2_ros/create_timer_ros.h>


namespace rm_serial_port::utils {
    BuffTargetCalc::BuffTargetCalc(rclcpp::Node *node) : node(node) {

        tf2_buffer_ = std::make_shared<tf2_ros::Buffer>(node->get_clock());
        auto timer_interface = std::make_shared<tf2_ros::CreateTimerROS>(
                node->get_node_base_interface(), node->get_node_timers_interface());
        tf2_buffer_->setCreateTimerInterface(timer_interface);
        tf2_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf2_buffer_);

        // {
        //     rcl_interfaces::msg::ParameterDescriptor desc;
        //     rcl_interfaces::msg::FloatingPointRange r;
        //     r.set__from_value(0 + std::numeric_limits<float>::epsilon()).set__to_value(100);
        //     desc.description = "子弹射速";
        //     desc.floating_point_range.push_back(r);
        //     node->declare_parameter("tc.v0", 23.8, desc);
        // }
        // params_callback_handle = node->add_on_set_parameters_callback(
        //         std::bind(&BuffTargetCalc::param_callback, this, std::placeholders::_1));
        // auto r = param_callback(node->get_parameters({"tc.v0"}));
        // if (!r.successful) {
        //     RCLCPP_FATAL(node->get_logger(), "Can not init param: " + r.reason);
        // }
    }

    rcl_interfaces::msg::SetParametersResult BuffTargetCalc::param_callback(const std::vector<rclcpp::Parameter> &params) {
        rcl_interfaces::msg::SetParametersResult result;
        result.successful = true;
        for (const auto &param: params) {
            bool success;
            const auto &name = param.get_name();
            if (name == "tc.v0") {
                double v0 = param.as_double();
                if ((success = (v0 > 0)))
                    setV0(v0);
                else
                    result.reason = "Non positive numbers are not allowed \"tc.v0\"";
            } else
                success = true;
            result.successful &= success;
        }
        return result;
    }

    void BuffTargetCalc::setV0(double v0) { this->v0 = v0, this->g_v02 = g / (v0 * v0); }
    void BuffTargetCalc::setTimeDelta(double time_delta) { this->time_delta = time_delta; }

    bool BuffTargetCalc::addCenterPos(const rm_interface::msg::BuffData::SharedPtr &data) {
        if (this->centerPositions.size() < 40) {
            geometry_msgs::msg::PoseStamped target;
            target.header = data->header;
            target.pose = data->pose;

            transformToGun(target);// TODO 参数指定最低PNP拟合点数

            this->centerPositions.emplace_back(target.pose.position);
            RCLCPP_INFO_STREAM(node->get_logger(), "PF:PNP Flittering(" << centerPositions.size() << "/40)");
            return true;
        } else {
            return false;
        }
    }

    geometry_msgs::msg::Point BuffTargetCalc::getPosition(const rm_interface::msg::BuffData::SharedPtr &data) {
        geometry_msgs::msg::PoseStamped target;
        target.header = data->header;
        target.pose = data->pose;

        transformToGun(target);
        geometry_msgs::msg::Pose temp = rotatePoseWithEulerAngles(target.pose, 0, -PI2 + data->angle /*预测角度，正为顺时针*/, PI2);
        target.pose.position = moveAlongPoseDirection(temp, 0.7);

        return target.pose.position;
    }

    /// 计算弹道补偿值
    /// @param p 攻击位置
    /// @return 枪口上抬角度
    double BuffTargetCalc::getAlpha(const geometry_msgs::msg::Point &p) const {
        const auto X2 = std::pow(p.x, 2) + std::pow(p.y, 2);
        const auto Y = -p.z;
        const auto l = std::sqrt(X2 + std::pow(Y, 2));
        const auto sin0 = Y / l;

        const auto a = (std::asin(sin0) - std::asin((g_v02 * l * (1 - std::pow(sin0, 2))) - sin0)) / 2.0;

        // 给补偿减值是向上补偿，加值是向下补偿
        return a - 0.07;
    }

    /// 转换结果
    /// @param attack 是否要攻击
    /// @param position 变换前攻击位置
    /// @details 会叠加弹道补偿数据
    BuffTargetCalc::BuffTarget BuffTargetCalc::getResult(bool attack, float angle, geometry_msgs::msg::PoseStamped &pose) const {
        transformToGun(pose);

        pose.pose.position = calculateCenter(centerPositions);

        geometry_msgs::msg::Pose temp = rotatePoseWithEulerAngles(pose.pose, 0, -PI2 + angle /*预测角度，正为顺时针*/, PI2);
        pose.pose.position = moveAlongPoseDirection(temp, 0.7);

        auto pitch = getAlpha(pose.pose.position);
        auto yaw = std::atan2(pose.pose.position.y, pose.pose.position.x);
        return {attack, yaw, pitch};
    }

    /// 获取最佳装甲板击打位置
    /// @param data 目标数据
    /// @return 攻击信息
    BuffTargetCalc::BuffTarget BuffTargetCalc::getBuff(const rm_interface::msg::BuffData::SharedPtr &data) const {

        geometry_msgs::msg::PoseStamped target;
        target.header = data->header;
        target.pose = data->pose;

        return getResult(true, data->angle, target);
    }


    void BuffTargetCalc::transformToGun(geometry_msgs::msg::PoseStamped &pose) const {
        try {
            geometry_msgs::msg::TransformStamped transform_stamped;

            transform_stamped = tf2_buffer_->lookupTransform("odom", pose.header.frame_id, tf2::TimePointZero);
            geometry_msgs::msg::PoseStamped target;
            //pose.header.frame_id="camera_link";
            tf2::doTransform(pose, target, transform_stamped);
            pose.header = target.header;
            pose.pose = target.pose;

        } catch (tf2::LookupException &e) {
            RCLCPP_ERROR_STREAM_THROTTLE(node->get_logger(), *node->get_clock(), 100, "tf2::LookupException: " << e.what());
        } catch (tf2::ConnectivityException &e) {
            RCLCPP_ERROR_STREAM_THROTTLE(node->get_logger(), *node->get_clock(), 100, "tf2::ConnectivityException: " << e.what());
        } catch (tf2::ExtrapolationException &e) {
            RCLCPP_ERROR_STREAM_THROTTLE(node->get_logger(), *node->get_clock(), 100, "tf2::ExtrapolationException: " << e.what());
        } catch (tf2::InvalidArgumentException &e) {
            RCLCPP_ERROR_STREAM_THROTTLE(node->get_logger(), *node->get_clock(), 100, "tf2::InvalidArgumentException: " << e.what());
        }
    }

    std::vector<geometry_msgs::msg::Point> BuffTargetCalc::getTrailStripSimple(const geometry_msgs::msg::Point &target, int num_points, float max_time) {

        std::vector<geometry_msgs::msg::Point> trajectory;
        if (num_points <= 0) return trajectory;

        auto pitch = getAlpha(target);
        auto yaw = std::atan2(target.y, target.x);

        // 计算初速度分量
        const double v0x = v0 * cos(pitch) * cos(yaw);
        const double v0y = v0 * cos(pitch) * sin(yaw);
        const double v0z = -v0 * sin(pitch);

        // 计算飞行时间（考虑z方向运动）
        double total_time = max_time;

        // 生成轨迹点
        for (int i = 0; i < num_points; ++i) {
            const double t = total_time * static_cast<double>(i) / (num_points - 1);
            geometry_msgs::msg::Point p;
            p.x = v0x * t;
            p.y = v0y * t;
            p.z = v0z * t - 0.5 * g * t * t;// 重力补偿
            trajectory.push_back(p);
        }

        std::vector<geometry_msgs::msg::Point> trajectory_strip;
        for (size_t i = 0; i < trajectory.size() - 1; ++i) {
            trajectory_strip.push_back(trajectory[i]);
            trajectory_strip.push_back(trajectory[i + 1]);
        }

        return trajectory_strip;
    }

    std::vector<geometry_msgs::msg::Point> BuffTargetCalc::getTrailStrip(const geometry_msgs::msg::Point &target, int num_points, float max_time) {

        std::vector<geometry_msgs::msg::Point> trajectory;
        if (num_points <= 0) return trajectory;

        auto pitch = getAlpha(target);
        auto yaw = std::atan2(target.y, target.x);

        // 计算初速度分量
        double vx = v0 * cos(pitch) * cos(yaw);
        double vy = v0 * cos(pitch) * sin(yaw);
        double vz = -v0 * sin(pitch);

        // 初始化位置
        geometry_msgs::msg::Point p;
        p.x = 0.21;
        p.y = 0;
        p.z = 0;

        // 数值积分步长
        const double dt = max_time / (num_points - 1);

        // 生成轨迹点
        for (int i = 0; i < num_points; ++i) {
            // 保存当前点
            trajectory.push_back(p);

            // 计算阻力加速度 (F = -k*v -> a = -k/m * v)
            const double ax = -k / m * vx;
            const double ay = -k / m * vy;
            const double az = -k / m * vz - g;// 重力向下

            // 更新速度和位置（欧拉法）
            vx += ax * dt;
            vy += ay * dt;
            vz += az * dt;

            p.x += vx * dt;
            p.y += vy * dt;
            p.z += vz * dt;
        }

        std::vector<geometry_msgs::msg::Point> trajectory_strip;
        for (size_t i = 0; i < trajectory.size() - 1; ++i) {
            trajectory_strip.push_back(trajectory[i]);
            trajectory_strip.push_back(trajectory[i + 1]);
        }

        return trajectory_strip;
    }

    geometry_msgs::msg::Pose BuffTargetCalc::rotatePoseWithEulerAngles(
            const geometry_msgs::msg::Pose &input_pose,
            double roll, double pitch, double yaw) const {
        geometry_msgs::msg::Pose output_pose;

        // 保持相同的位置
        output_pose.position = input_pose.position;

        // 将输入姿态的四元数转换为Eigen格式
        Eigen::Quaterniond input_quat(
                input_pose.orientation.w,
                input_pose.orientation.x,
                input_pose.orientation.y,
                input_pose.orientation.z);

        // 创建欧拉角旋转四元数（按照Z-Y-X顺序，即yaw-pitch-roll）
        Eigen::Quaterniond rotation_quat =
                Eigen::AngleAxisd(yaw, Eigen::Vector3d::UnitZ()) *  // Yaw (Z轴)
                Eigen::AngleAxisd(pitch, Eigen::Vector3d::UnitY()) *// Pitch (Y轴)
                Eigen::AngleAxisd(roll, Eigen::Vector3d::UnitX());  // Roll (X轴)

        // 组合旋转（先应用原始旋转，再应用欧拉角旋转）
        Eigen::Quaterniond output_quat = input_quat * rotation_quat;

        // 转换为geometry_msgs格式
        output_pose.orientation.x = output_quat.x();
        output_pose.orientation.y = output_quat.y();
        output_pose.orientation.z = output_quat.z();
        output_pose.orientation.w = output_quat.w();

        return output_pose;
    }

    geometry_msgs::msg::Point BuffTargetCalc::moveAlongPoseDirection(
            const geometry_msgs::msg::Pose &pose,
            float distance) const {
        geometry_msgs::msg::Point new_point;

        // 将姿态的四元数转换为Eigen格式
        Eigen::Quaternionf quat(
                pose.orientation.w,
                pose.orientation.x,
                pose.orientation.y,
                pose.orientation.z);

        // 获取姿态的前向方向（假设为X轴正方向）
        Eigen::Vector3f forward_dir = quat * Eigen::Vector3f::UnitX();

        // 计算新位置
        new_point.x = pose.position.x + forward_dir.x() * distance;
        new_point.y = pose.position.y + forward_dir.y() * distance;
        new_point.z = pose.position.z + forward_dir.z() * distance;

        return new_point;
    }

    geometry_msgs::msg::Point BuffTargetCalc::calculateCenter(const std::vector<geometry_msgs::msg::Point> &points) const {
        double sum_x = 0.0, sum_y = 0.0, sum_z = 0.0;
        for (const auto &point: points) {
            sum_x += point.x;
            sum_y += point.y;
            sum_z += point.z;
        }

        double n = static_cast<double>(points.size());
        geometry_msgs::msg::Point center;
        center.x = sum_x / n;
        center.y = sum_y / n;
        center.z = sum_z / n;
        return center;
    }
}// namespace rm_serial_port::utils