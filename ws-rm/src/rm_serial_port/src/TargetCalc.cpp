#include "rm_serial_port/TargetCalc.h"
#include "rm_common/defs.h"
#include <cmath>
#include <geometry_msgs/msg/detail/point_stamped__struct.hpp>
#include <math.h>
#include <opencv2/core/types.hpp>
#include <rclcpp/logger.hpp>
#include <rclcpp/logging.hpp>
#include <tf2/convert.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.h>
#include <tf2_ros/create_timer_ros.h>


namespace rm_serial_port::utils {
    TargetCalc::TargetCalc(rclcpp::Node *node) : node(node) {

        tf2_buffer_ = std::make_shared<tf2_ros::Buffer>(node->get_clock());
        auto timer_interface = std::make_shared<tf2_ros::CreateTimerROS>(
                node->get_node_base_interface(), node->get_node_timers_interface());
        tf2_buffer_->setCreateTimerInterface(timer_interface);
        tf2_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf2_buffer_);

        frame_gun = node->declare_parameter("frame.odom", "gun_link");

        {
            rcl_interfaces::msg::ParameterDescriptor desc;
            rcl_interfaces::msg::FloatingPointRange r;
            r.set__from_value(0 + std::numeric_limits<float>::epsilon()).set__to_value(100);
            desc.description = "子弹射速";
            desc.floating_point_range.push_back(r);
            node->declare_parameter("tc.v0", 30.0, desc);
        }
        {
            rcl_interfaces::msg::ParameterDescriptor desc;
            rcl_interfaces::msg::FloatingPointRange r;
            r.set__from_value(0 + std::numeric_limits<float>::epsilon()).set__to_value(90 * d2r);
            desc.description = "攻击最小角度差值(弧度)";
            desc.floating_point_range.push_back(r);
            node->declare_parameter("tc.amy", 30.0 * d2r, desc);
        }
        {
            rcl_interfaces::msg::ParameterDescriptor desc;
            rcl_interfaces::msg::FloatingPointRange r;
            r.set__from_value(0 + std::numeric_limits<float>::epsilon()).set__to_value(100);
            desc.description = "反小陀螺模式旋转速度阈值";
            desc.floating_point_range.push_back(r);
            node->declare_parameter("tc.min_gyro_thresold", M_PI_2, desc);
        }
        {
            rcl_interfaces::msg::ParameterDescriptor desc;
            rcl_interfaces::msg::FloatingPointRange r;
            r.set__from_value(-5).set__to_value(5);
            desc.description = "预测时间补偿(s)";
            desc.floating_point_range.push_back(r);
            node->declare_parameter("tc.time_delta", 0.0, desc);
        }
        {
            rcl_interfaces::msg::ParameterDescriptor desc;
            rcl_interfaces::msg::FloatingPointRange r;
            r.set__from_value(-5).set__to_value(5);
            desc.description = "小陀螺预测时间补偿(s)";
            desc.floating_point_range.push_back(r);
            node->declare_parameter("tc.gyro_time_delta", 0.0, desc);
        }
        {
            rcl_interfaces::msg::ParameterDescriptor desc;
            rcl_interfaces::msg::FloatingPointRange r;
            r.set__from_value(-5).set__to_value(5);
            desc.description = "电机响应速度";
            desc.floating_point_range.push_back(r);
            node->declare_parameter("tc.yaw_speed", 0.0, desc);
        }


        params_callback_handle = node->add_on_set_parameters_callback(
                std::bind(&TargetCalc::param_callback, this, std::placeholders::_1));
        auto r = param_callback(node->get_parameters({"tc.v0", "tc.amy", "tc.min_gyro_thresold", "tc.time_delta", "tc.gyro_time_delta", "tc.yaw_speed"}));
        if (!r.successful) {
            RCLCPP_FATAL(node->get_logger(), "Can not init param: " + r.reason);
        }

        predict_armor_marker_.type = visualization_msgs::msg::Marker::SPHERE;
        predict_armor_marker_.lifetime.sec = 1;
        predict_armor_marker_.scale.x = predict_armor_marker_.scale.y = predict_armor_marker_.scale.z = 0.05;
        predict_armor_marker_.color.a = 1.0;
        predict_armor_marker_.color.r = 1.0;
        predict_armor_marker_.color.g = 1.0;
        predict_armor_marker_.color.b = 0.0;
        predict_marker_pub_ = node->create_publisher<visualization_msgs::msg::MarkerArray>("/tracker/preict_marker", 10);
    }

    rcl_interfaces::msg::SetParametersResult TargetCalc::param_callback(const std::vector<rclcpp::Parameter> &params) {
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
            } else if (name == "tc.amy") {
                double amy = param.as_double();
                if ((success = (amy >= 0)))
                    setAMY(amy);
                else
                    result.reason = "Negative numbers are not allowed \"tc.amy\"";
            } else if (name == "tc.min_gyro_thresold") {
                double min_gyro = param.as_double();
                if ((success = (min_gyro >= 0)))
                    setMinGyroThreshold(min_gyro);
                else
                    result.reason = "Non positive numbers are not allowed \"tc.min_gyro_thresold\"";
            } else if (name == "tc.time_delta") {
                double t = param.as_double();
                if ((success = (-5 <= t && t <= 5)))
                    setTimeDelta(t);
                else
                    result.reason = "\"tc.time_delta\" need in [-5, 5]";
            } else if (name == "tc.gyro_time_delta") {
                double t = param.as_double();
                if ((success = (-5 <= t && t <= 5)))
                    setGyroTimeDelta(t);
                else
                    result.reason = "\"tc.gyro_time_delta\" need in [-5, 5]";
            } else if (name == "tc.yaw_speed") {

                double t = param.as_double();
                if ((success = (-5 <= t && t <= 5)))
                    setYawSpeed(t);
                else
                    result.reason = "\"tc.yaw_speed\" need in [-5, 5]";
            } else
                success = true;
            result.successful &= success;
        }
        return result;
    }

    void TargetCalc::setV0(double v0) { this->v0 = v0, this->g_v02 = g / (v0 * v0); }
    void TargetCalc::setAMY(double attack_max_yaw) { this->attack_max_yaw = attack_max_yaw; }
    void TargetCalc::setMinGyroThreshold(double min_gyro_threshold) { this->min_gyro_threshold = min_gyro_threshold; }
    void TargetCalc::setMaxGyroThreshold(double max_gyro_threshold) { this->max_gyro_threshold = max_gyro_threshold; }
    void TargetCalc::setTimeDelta(double time_delta) { this->time_delta = time_delta; }
    void TargetCalc::setGyroTimeDelta(double gyro_time_delta) { this->gyro_time_delta = gyro_time_delta; }
    void TargetCalc::setYawSpeed(float yaw_speed) { this->yaw_speed = yaw_speed; }

    /// 获取飞行时间 t
    /// @param data 目标数据
    /// @param dt 数据采集到最新的时间差
    /// @return 从数据采集到子弹命中的时间差
    double TargetCalc::getT(const rm_interface::msg::RmTarget::SharedPtr &data, double dt) const {
        const auto X2 = std::pow(data->position.x + data->velocity.x * dt, 2) +
                        std::pow(data->position.y + data->velocity.y * dt, 2);
        const auto Y = -data->position.z + data->velocity.z * dt;
        const auto l = std::sqrt(X2 + std::pow(Y, 2));
        const auto sin0 = Y / l;


        const auto a = (std::asin(sin0) - std::asin((g_v02 * l * (1 - std::pow(sin0, 2))) - sin0)) / 2.0;

        const auto X = std::sqrt(X2);
        const auto t = X / (std::cos(a) * v0);
        return dt + t;
    }

    /// 计算弹道补偿值
    /// @param p 攻击位置
    /// @return 枪口上抬角度
    double TargetCalc::getAlpha(const geometry_msgs::msg::Point &p) const {
        const auto X2 = std::pow(p.x, 2) + std::pow(p.y, 2);
        const auto Y = -p.z;
        const auto l = std::sqrt(X2 + std::pow(Y, 2));
        const auto sin0 = Y / l;

        const auto a = (std::asin(sin0) - std::asin((g_v02 * l * (1 - std::pow(sin0, 2))) - sin0)) / 2.0;
        return a;
    }

    /// 转换结果
    /// @param attack 是否要攻击
    /// @param position 变换前攻击位置
    /// @details 会叠加弹道补偿数据
    TargetCalc::ArmorTarget TargetCalc::getResult(bool attack, geometry_msgs::msg::PointStamped &position) const {
        //transformToGun(position);
        auto pitch = std::atan2(position.point.z, std::sqrt(std::pow(position.point.x, 2) + std::pow(position.point.y, 2)));
        RCLCPP_INFO_STREAM_THROTTLE(node->get_logger(), *node->get_clock(), 1e3, "TC: " << position.point.z << "; " << pitch);
        auto yaw = std::atan2(position.point.y, position.point.x);
        return {attack, yaw, pitch};
    }

    bool TargetCalc::canAttack(const cv::Point2d &car_center, const cv::Point2d &armor_center, double yaw, const bool &is_lg) const {
        yaw += M_PI_2;
        const auto w = (is_lg ? ifr_interface::defs::rm::const_values::arm_lg_w : ifr_interface::defs::rm::const_values::arm_sm_w) / 2;
        cv::Point2d v(std::cos(yaw) * w, std::sin(yaw) * w);

        /// 判断圆心指向车中心的向量 与 装甲板左侧点指向右侧点的向量 是否有交点
        return cross_test(car_center, armor_center - v, armor_center + v);
    }

    bool TargetCalc::cross_test(const cv::Point2d &B, const cv::Point2d &C, const cv::Point2d &D) {
        if ((std::min(0.0, B.x) <= std::max(C.x, D.x) &&
             std::min(C.x, D.x) <= std::max(0.0, B.x) &&
             std::min(0.0, B.y) <= std::max(C.y, D.y) &&
             std::min(C.y, D.y) <= std::max(0.0, B.y))) {// 快速排斥实验

            // 跨立实验
            double ACxAB = (C.x - 0.0) * (B.y - 0.0) - (C.y - 0.0) * (B.x - 0.0);
            double ADxAB = (D.x - 0.0) * (B.y - 0.0) - (D.y - 0.0) * (B.x - 0.0);
            double CAxCD = (0.0 - C.x) * (D.y - C.y) - (0.0 - C.y) * (D.x - C.x);
            double CBxCD = (B.x - C.x) * (D.y - C.y) - (B.y - C.y) * (D.x - C.x);

            // 判断两个数是否符号相反
            return ((ACxAB < 0 && ADxAB > 0) || (ACxAB > 0 && ADxAB < 0)) &&
                   ((CAxCD < 0 && CBxCD > 0) || (CAxCD > 0 && CBxCD < 0));
        } else
            return false;
    }

    void TargetCalc::publishPredictTarget(geometry_msgs::msg::PointStamped target) const {
        visualization_msgs::msg::MarkerArray marker_array;
        predict_armor_marker_.header = target.header;
        predict_armor_marker_.pose.position = target.point;
        marker_array.markers.emplace_back(predict_armor_marker_);
        predict_marker_pub_->publish(marker_array);
    }
    double TargetCalc::getCurrentYaw() const {
        try {
            // 查找 odom 到 云台偏航轴(gimbal_yaw_link) 的坐标变换
            // 注意："gimbal_yaw_link" 应该替换为你自己 URDF 模型中代表云台Yaw轴的 frame_id
            auto t = tf2_buffer_->lookupTransform("odom", "gimbal_middle_link", tf2::TimePointZero);

            // 1. 从变换关系 t 中提取四元数
            tf2::Quaternion q(
                    t.transform.rotation.x,
                    t.transform.rotation.y,
                    t.transform.rotation.z,
                    t.transform.rotation.w);

            // 2. 将四元数转换为 3x3 矩阵
            tf2::Matrix3x3 m(q);
            double roll, pitch, yaw;
            m.getRPY(roll, pitch, yaw);
            return yaw;

        } catch (std::exception &ex) {
            RCLCPP_ERROR_STREAM_THROTTLE(node->get_logger(), *node->get_clock(), 1000,
                                         "无法获取云台 Yaw 角: " << ex.what());
            return 0.0;// 发生异常时返回 0 或上一帧的值
        }
    }
    double TargetCalc::getYawAtTime(const rclcpp::Time &stamp) const {
        try {
            auto t = tf2_buffer_->lookupTransform(
                    "odom",
                    "gimbal_middle_link",
                    stamp// ⭐ 关键：用数据时间戳
            );

            tf2::Quaternion q(
                    t.transform.rotation.x,
                    t.transform.rotation.y,
                    t.transform.rotation.z,
                    t.transform.rotation.w);

            tf2::Matrix3x3 m(q);
            double roll, pitch, yaw;
            m.getRPY(roll, pitch, yaw);

            return yaw;

        } catch (std::exception &ex) {
            RCLCPP_ERROR_STREAM_THROTTLE(
                    node->get_logger(), *node->get_clock(), 1000,
                    "获取历史Yaw失败: " << ex.what());
            return 0.0;
        }
    }

    float get_delta_ang_pi(float target_angle, float current_angle) {
        float delta = target_angle - current_angle;

        // 如果差值大于 PI，说明反向转更近
        if (delta > M_PI) {
            delta -= 2.0f * M_PI;
        }
        // 如果差值小于 -PI，说明正向转更近
        else if (delta < -M_PI) {
            delta += 2.0f * M_PI;
        }

        return delta;
    }
    template<typename T>
    inline int sign(T val) {
        return (T(0) < val) - (val < T(0));
    }

    /// 获取最佳装甲板击打位置
    /// @param data 目标数据
    /// @return 攻击信息
    TargetCalc::ArmorTarget TargetCalc::getArmor(const rm_interface::msg::RmTarget::SharedPtr &data) const {
        ///结果值
        geometry_msgs::msg::PointStamped target;
        target.header = data->header;
        ///装甲板数量
        const auto amt = ifr_interface::defs::rm::armor_id::getNum(data->type);
        float allow_fire_ang_max = 0.f, allow_fire_ang_min = 0.f;

        ///变量引出
        const auto &r1 = data->radius_1, &r2 = data->radius_2;
        int use_1 = 1;
        int idx = 0;
        struct tar_pos tar_position[4];//最多只有四块装甲板
                                       //   float allow_fire_ang_max, allow_fire_ang_min;

        ///从数据采集到子弹命中的时间差
        auto t = std::max((node->now() - data->header.stamp).seconds(), 0.0);

        if (std::abs(data->v_yaw) > min_gyro_threshold) {// 如果目标的旋转速度超过阈值
                                                         /// 反小陀螺模式


            t = getT(data, t - gyro_time_delta);
            // cv::Point2d a2c;//装甲板指向车中心的向量
            // cv::Point2d o2a;//原点指向装甲板的向量
            float armor_x = 0.f, armor_y = 0.f, armor_z = 0.f;
            float r = 0.0;
            //, tmp_yaw, min_angle = 10;
            // int min_i = -1, t_i;
            cv::Point2d center{
                    data->position.x + data->velocity.x * t,
                    data->position.y + data->velocity.y * t,
                    //   data->position.z + data->velocity.z * t,
            };
            const auto cz = data->position.z + data->velocity.z * t;

            const auto yaw = data->yaw + data->v_yaw * t;

            float center_theta = atan2(center.y, center.x);
            float diff_angle = 2 * M_PI / amt;
            for (size_t i = 0; i < amt; i++) {
                float armor_yaw = yaw + i * diff_angle;
                float yaw_diff = get_delta_ang_pi(armor_yaw, center_theta);
                if (fabsf(yaw_diff) < diff_angle / 2) {
                    // armor_choose = 1;

                    // Only 4 armors has 2 radius and height
                    r = r1;
                    armor_z = cz;
                    if (amt == 4) {
                        r = use_1 ? r1 : r2;
                        armor_z = use_1 ? cz : (cz + data->dz);
                    } else if (amt == 3) {
                        r = r1;
                        // 适配前哨站: 根据序号 i 加上对应的高度差
                        if (i == 1) armor_z = cz + data->dz1;
                        if (i == 2) armor_z = cz + data->dz2;
                    }
                    // Robot state to armor
                    armor_x = center.x - r * cos(armor_yaw);
                    armor_y = center.y - r * sin(armor_yaw);

                    // Calculate angle of advance

                    float armor_z_next = cz;
                    if (amt == 4) {
                        r = !use_1 ? r1 : r2;
                        armor_z_next = !use_1 ? cz : (cz + data->dz);
                    } else if (amt == 3) {
                        if (data->v_yaw > 0) {
                            r = r1;
                            if (i == 1) armor_z_next = cz + data->dz2;
                            if (i == 2) armor_z_next = cz + data->dz1;
                        }
                        if (data->v_yaw < 0) {
                            r = r1;
                            if (i == 1) armor_z_next = cz + data->dz1;
                            if (i == 2) armor_z_next = cz + data->dz2;
                        }
                    }
                    float next_armor_yaw =
                            armor_yaw -
                            sign(data->v_yaw) * diff_angle;// TODO: use future span to calculate
                                                           // target delta angle
                    float armor_x_next = center.x - r * cos(next_armor_yaw);
                    float armor_y_next = center.y - r * sin(next_armor_yaw);

                    float yaw_motor_delta =
                            get_delta_ang_pi(atan2(armor_y, armor_x),
                                             atan2(armor_y_next, armor_x_next));

                    float angle_of_advance =
                            fabsf(yaw_motor_delta) / yaw_speed * abs(data->v_yaw) / 2;

                    float est_yaw = 0.0f;
                    float est_x = 0.0f, est_y = 0.0f, est_z = 0.0f;
                    if (sign(data->v_yaw) * yaw_diff < diff_angle / 2 - angle_of_advance ||
                        angle_of_advance > diff_angle / 4) {
                        est_x = armor_x;
                        est_y = armor_y;
                        est_z = armor_z;
                        est_yaw = armor_yaw;
                    } else {
                        est_x = armor_x_next;
                        est_y = armor_y_next;
                        est_z = armor_z_next;
                        est_yaw = next_armor_yaw;
                    }

                    // Calculate fire control params
                    float armor_w;
                    if (data->type == 1)
                        armor_w = LARGE_ARMOR_WIDTH;
                    else
                        armor_w = SMALL_ARMOR_WIDTH;
                    float ax = est_x - 0.5f * armor_w * sin(est_yaw);
                    float ay = est_y + 0.5f * armor_w * cos(est_yaw);
                    float bx = est_x + 0.5f * armor_w * sin(est_yaw);
                    float by = est_y - 0.5f * armor_w * cos(est_yaw);
                    float angle_a = atan2(ay, ax);
                    float angle_b = atan2(by, bx);
                    float angle_c = atan2(est_y, est_x);
                    allow_fire_ang_max = angle_c - angle_b;
                    allow_fire_ang_min = angle_c - angle_a;
                    target.point.x = est_x;
                    target.point.y = est_y;
                    target.point.z = est_z;
                    publishPredictTarget(target);
                    // double current_yaw = getYawAtTime(data->header.stamp);
                    double current_yaw = getCurrentYaw();
                    float control_delta_angle = get_delta_ang_pi(angle_c, current_yaw);
                    if (control_delta_angle < allow_fire_ang_max && control_delta_angle > allow_fire_ang_min)
                        return getResult(true, target);
                    else
                        return getResult(false, target);
                    //break;
                }
                //  else {
                //     armor_choose = 0;
                // }
                use_1 = !use_1;
            }
        }
        //fire_ctrl(allow_fire_ang_max, allow_fire_ang_min, target);
        ///线性运动情况

        t = getT(data, t - time_delta);
        ///子弹命中时, yaw轴旋转角度
        const auto yaw = data->yaw + data->v_yaw * t;
        for (int i = 0; i < 4; i++) {
            float tmp_yaw = yaw + i * (2 * M_PI / amt);
            float r = use_1 ? r1 : r2;
            tar_position[i].x = data->position.x - r * cos(tmp_yaw);
            tar_position[i].y = data->position.y - r * sin(tmp_yaw);
            tar_position[i].z = use_1 ? data->position.z : data->position.z + data->dz;
            tar_position[i].yaw = tmp_yaw;
            use_1 = !use_1;
        }

        // //计算枪管到目标装甲板yaw最小的那个装甲板
        // float yaw_diff_min = fabsf(0 - tar_position[0].yaw);
        // for (int i = 1; i < 4; i++) {
        //     float temp_yaw_diff = fabsf(0 - tar_position[i].yaw);
        //     if (temp_yaw_diff < yaw_diff_min) {
        //         yaw_diff_min = temp_yaw_diff;
        //         idx = i;
        //     }
        // }

        ///计算距离最近的装甲板
        float dis_diff_min = sqrt(tar_position[0].x * tar_position[0].x + tar_position[0].y * tar_position[0].y);

        for (int i = 1; i < 4; i++) {
            float temp_dis_diff = sqrt(tar_position[i].x * tar_position[0].x + tar_position[i].y * tar_position[0].y);
            if (temp_dis_diff < dis_diff_min) {
                dis_diff_min = temp_dis_diff;
                idx = i;
            }
        }

        target.point.x = tar_position[idx].x + data->velocity.x * t;
        target.point.y = tar_position[idx].y + data->velocity.y * t;
        target.point.z = tar_position[idx].z + data->velocity.z * t;
        publishPredictTarget(target);

        ///当前时刻目标和枪管的yaw值差
        geometry_msgs::msg::PointStamped tmp_gun_target = toGun(target);
        auto tmp_gun_yaw = std::atan2(tmp_gun_target.point.y, tmp_gun_target.point.x);

        if (abs(tmp_gun_yaw) > attack_max_yaw)
            return getResult(false, target);
        else
            return getResult(true, target);
    }


    geometry_msgs::msg::PointStamped TargetCalc::toOdom(const geometry_msgs::msg::PointStamped &src) {
        try {
            geometry_msgs::msg::PointStamped dst;
            // tf2_buffer_->transform(src, dst, "odom",);
            auto t = tf2_buffer_->lookupTransform("odom", src.header.frame_id, tf2::TimePointZero);
            tf2::doTransform(src, dst, t);
            return dst;
        } catch (std::exception &ex) {
            RCLCPP_ERROR_STREAM_THROTTLE(node->get_logger(), *node->get_clock(), 100, "Can toOdom1: " << ex.what());
            return src;
        }
    }
    geometry_msgs::msg::PointStamped TargetCalc::toGimabalLink(const geometry_msgs::msg::PointStamped &src) {
        try {
            geometry_msgs::msg::PointStamped dst;
            // tf2_buffer_->transform(src, dst, "odom",);
            auto t = tf2_buffer_->lookupTransform("gimbal_link", src.header.frame_id, tf2::TimePointZero);
            tf2::doTransform(src, dst, t);
            return dst;
        } catch (std::exception &ex) {
            RCLCPP_ERROR_STREAM_THROTTLE(node->get_logger(), *node->get_clock(), 100, "Can toGimbal1: " << ex.what());
            return src;
        }
    }
    geometry_msgs::msg::PointStamped TargetCalc::toGun(geometry_msgs::msg::PointStamped src) const {
        try {
            geometry_msgs::msg::PointStamped dst;
            // tf2_buffer_->transform(src, dst, "odom",);
            auto t = tf2_buffer_->lookupTransform("gun_link", src.header.frame_id, tf2::TimePointZero);
            tf2::doTransform(src, dst, t);
            return dst;
        } catch (std::exception &ex) {
            RCLCPP_ERROR_STREAM_THROTTLE(node->get_logger(), *node->get_clock(), 100, "Can toGun1: " << ex.what());
            return src;
        }
    }

    void TargetCalc::transformToGun(geometry_msgs::msg::PointStamped &position) const {
        try {
            auto t = tf2_buffer_->lookupTransform(position.header.frame_id, frame_gun, tf2::TimePointZero);
            geometry_msgs::msg::PointStamped zero, target;
            zero.header = position.header;
            tf2::doTransform(zero, target, t);
            position.point.x -= target.point.x;
            position.point.y -= target.point.y;
            position.point.z -= target.point.z;
        } catch (tf2::LookupException &e) {
            RCLCPP_ERROR_STREAM_THROTTLE(node->get_logger(), *node->get_clock(), 100, "Can not get gun(" << frame_gun << ") -> gimbal(" << position.header.frame_id << "), tf2::LookupException: " << e.what());
        } catch (tf2::ConnectivityException &e) {
            RCLCPP_ERROR_STREAM_THROTTLE(node->get_logger(), *node->get_clock(), 100, "Can not get gun(" << frame_gun << ") -> gimbal(" << position.header.frame_id << "), tf2::ConnectivityException: " << e.what());
        } catch (tf2::ExtrapolationException &e) {
            RCLCPP_ERROR_STREAM_THROTTLE(node->get_logger(), *node->get_clock(), 100, "Can not get gun(" << frame_gun << ") -> gimbal(" << position.header.frame_id << "), tf2::ExtrapolationException: " << e.what());
        } catch (tf2::InvalidArgumentException &e) {
            RCLCPP_ERROR_STREAM_THROTTLE(node->get_logger(), *node->get_clock(), 100, "Can not get gun(" << frame_gun << ") -> gimbal(" << position.header.frame_id << "), tf2::InvalidArgumentException: " << e.what());
        }
    }

    void TargetCalc::compute_yaw_pitch_diff(
            const geometry_msgs::msg::Point &p1,
            const geometry_msgs::msg::Point &p2,
            double &delta_yaw, double &delta_pitch) {
        // X-Z平面投影
        double dot_xz = p1.x * p2.x + p1.z * p2.z;
        double mod1_xz = std::sqrt(p1.x * p1.x + p1.z * p1.z);
        double mod2_xz = std::sqrt(p2.x * p2.x + p2.z * p2.z);
        double cos_theta_xz = (mod1_xz > 0 && mod2_xz > 0) ? dot_xz / (mod1_xz * mod2_xz) : std::numeric_limits<double>::quiet_NaN();
        cos_theta_xz = std::clamp(cos_theta_xz, -1.0, 1.0);
        delta_yaw = std::acos(cos_theta_xz);

        // Y-Z平面投影
        double dot_yz = p1.y * p2.y + p1.z * p2.z;
        double mod1_yz = std::sqrt(p1.y * p1.y + p1.z * p1.z);
        double mod2_yz = std::sqrt(p2.y * p2.y + p2.z * p2.z);
        double cos_theta_yz = (mod1_yz > 0 && mod2_yz > 0) ? dot_yz / (mod1_yz * mod2_yz) : std::numeric_limits<double>::quiet_NaN();
        cos_theta_yz = std::clamp(cos_theta_yz, -1.0, 1.0);
        delta_pitch = std::acos(cos_theta_yz);
    }
}// namespace rm_serial_port::utils