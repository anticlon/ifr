#ifndef IFR_ROS2_CV__PACKAGE_RM_SERIAL_PORT__BUFFTARGETCALC__H
#define IFR_ROS2_CV__PACKAGE_RM_SERIAL_PORT__BUFFTARGETCALC__H
#include <Eigen/Eigen>
#include <geometry_msgs/msg/detail/point__struct.hpp>
#include <geometry_msgs/msg/detail/point_stamped__struct.hpp>
#include <geometry_msgs/msg/detail/pose_stamped__struct.hpp>
#include <geometry_msgs/msg/point.hpp>
#include <geometry_msgs/msg/pose.hpp>
#include <opencv2/core/types.hpp>
#include <opencv2/opencv.hpp>
#include <rclcpp/logging.hpp>
#include <rclcpp/node.hpp>
#include <rm_interface/msg/detail/buff_data__struct.hpp>
#include <tf2/LinearMath/Matrix3x3.h>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2/LinearMath/Transform.h>
#include <tf2/LinearMath/Vector3.h>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <vector>

namespace rm_serial_port::utils {
    ///@brief 目标计算模块
    ///@details 用于从预测器输出结果选择最佳攻击
    class BuffTargetCalc {
    public:
        struct BuffTarget {
            bool can_attack;
            double move_x;
            double move_y;
        };

    private:
        static constexpr const double PI2 = M_PI * 0.5f;

        static constexpr const double g = 9.80665;///< 重力加速度
        static constexpr const double k = 0.0017; ///< 弹丸风阻系数
        static constexpr const double m = 0.0032; ///< 弹丸重量KG

        double v0, g_v02;//g_v02 = g/(v0^2)

        double time_delta;///< 预测时间补偿(s)

        std::vector<geometry_msgs::msg::Point> centerPositions;

        std::shared_ptr<tf2_ros::Buffer> tf2_buffer_;
        std::shared_ptr<tf2_ros::TransformListener> tf2_listener_;
        std::string frame_gun;//枪口坐标系名称

        rclcpp::Node *node;
        rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr params_callback_handle;///< 监听回调句柄

        rcl_interfaces::msg::SetParametersResult param_callback(const std::vector<rclcpp::Parameter> &params);
        void setV0(double v0);
        void setTimeDelta(double time_delta);


        /// 计算弹道补偿值
        /// @param p 攻击位置
        /// @return 枪口上抬角度
        double getAlpha(const geometry_msgs::msg::Point &p) const;

        /// 转换结果
        /// @param attack 是否要攻击
        /// @param 变换前攻击位置
        /// @details 会叠加弹道补偿数据
        BuffTarget getResult(bool attack, float angle, geometry_msgs::msg::PoseStamped &position) const;

        /// 将坐标计算平移到枪口
        void transformToGun(geometry_msgs::msg::PoseStamped &position) const;

        geometry_msgs::msg::Point moveAlongPoseDirection(const geometry_msgs::msg::Pose &pose, float distance) const;

        geometry_msgs::msg::Pose rotatePoseWithEulerAngles(const geometry_msgs::msg::Pose &input_pose, double roll, double pitch, double yaw) const;

        geometry_msgs::msg::Point calculateCenter(const std::vector<geometry_msgs::msg::Point> &points) const;

    public:
        BuffTargetCalc(rclcpp::Node *node);

        /// 获取装甲板击打位置
        /// @param data 目标数据
        /// @return 攻击信息
        BuffTarget getBuff(const rm_interface::msg::BuffData::SharedPtr &data) const;

        bool addCenterPos(const rm_interface::msg::BuffData::SharedPtr &data);

        geometry_msgs::msg::Point getPosition(const rm_interface::msg::BuffData::SharedPtr &data);

        geometry_msgs::msg::Point getPnpResult() { return calculateCenter(centerPositions); };

        std::vector<geometry_msgs::msg::Point> getTrailStripSimple(const geometry_msgs::msg::Point &target, int num_points, float max_time = 1.2);

        std::vector<geometry_msgs::msg::Point> getTrailStrip(const geometry_msgs::msg::Point &target, int num_points, float max_time = 1.2);
    };
}// namespace rm_serial_port::utils

#endif// IFR_ROS2_CV__PACKAGE_RM_SERIAL_PORT__TARGETCALC__H
