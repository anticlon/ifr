#include "rm_armor_finder/PnP.h"
#include "rm_armor_finder/ippe.hpp"
#include <cmath>
#include <limits>
#include <opencv2/calib3d.hpp>
#include <rclcpp/logging.hpp>

namespace {
    /// 计算输入坐标相对相机实际角度，水平方向储存在angle_x，垂直方向角度储存在angle_y
    /// 需要包含math.h库
    /// @param coordinate_x 输入待计算物体横坐标
    /// @param coordinate_y 输入待计算物体纵坐标
    /// @param c_x 图像中心X
    /// @param c_y 图像中心Y
    /// @param f_x 相机x焦距,pix
    /// @param f_y 相机y焦距,pix
    /// @param angle_x 输出的经过计算的水平方向角度
    /// @param angle_y 输出的经过计算的垂直方向角度
    void calculate_angle(
            float coordinate_x, float coordinate_y,
            float c_x, float c_y,
            float f_x, float f_y,
            float &angle_x, float &angle_y) {
        float error_x = (float) (coordinate_x - c_x);
        float error_y = (float) (coordinate_y - c_y);
        //cout << "send_grid" << send_grid.region.height << endl;
        angle_x = std::atan2(error_x, (float) f_x);
        angle_y = std::atan2(error_y, (float) f_y);
    }
}// namespace
namespace rm_armor_finder {
    PnPSolver::PnPSolver(
            const Values *values,
            const std::array<double, 9> &camera_matrix,
            const std::vector<double> &dist_coeffs)
        : values(values),
          camera_matrix(cv::Mat(3, 3, CV_64F, const_cast<double *>(camera_matrix.data())).clone()),
          dist_coeffs(cv::Mat(1, 5, CV_64F, const_cast<double *>(dist_coeffs.data())).clone()) {

        for (int is_lg = 0; is_lg <= 1; is_lg++) {
            //单位: 米
            double half_y = (is_lg ? values->arm_lg_w : values->arm_sm_w) / 2.0 / 1000;
            double half_z = values->arm_l_h / 2.0 / 1000;
            auto &armor = (is_lg ? armor_lg : armor_sm);

            // 从左上开始逆时针, 左上, 左下, 右下, 右上
            // 模型坐标：x 向前，y 向左，z 向上
            // COORDINATE_SYSTEM_RIGHT_HANDED_Z_UP_X_FWD
            armor.emplace_back(0.0, half_y, half_z);
            armor.emplace_back(0.0, half_y, -half_z);
            armor.emplace_back(0.0, -half_y, -half_z);
            armor.emplace_back(0.0, -half_y, half_z);
        }
    }

    bool PnPSolver::solvePnP(const Armor &armor,
                             geometry_msgs::msg::Pose &pose, float &err1,
                             geometry_msgs::msg::Pose &other, float &err2,
                             float &tyaw, float &tpitch) {
        cv::Mat rvec1, tvec1, rvec2, tvec2;
        IPPE::PoseSolver::solveGeneric(
                armor.is_lg ? armor_lg : armor_sm,
                std::vector<cv::Point2f>(armor.apt.light_pt, armor.apt.light_pt + 4),
                camera_matrix, dist_coeffs,
                rvec1, tvec1, err1, rvec2, tvec2, err2);
        std::vector<cv::Point2f> center;
        //cv::undistortPoints(std::vector<cv::Point2f>{armor.apt.center}, center, camera_matrix, dist_coeffs);
        calculate_angle(
                armor.apt.center.x, armor.apt.center.y,
                // center[0].x, center[0].y,
                camera_matrix(0, 2), camera_matrix(1, 2),
                camera_matrix(0, 0), camera_matrix(1, 1),
                tyaw, tpitch);

        cv::Matx33d R1, R2;
        cv::Rodrigues(rvec1, R1);
        cv::Rodrigues(rvec2, R2);
        trans(R1, tvec1, pose);
        trans(R2, tvec2, other);

        return true;

        // const auto angle1 = atan2(R1(1, 0), R1(0, 0));
        // const auto angle2 = atan2(R2(1, 0), R2(0, 0));

        // const auto diff = armor.apt.light_pt[1] - armor.apt.light_pt[0] + armor.apt.light_pt[2] - armor.apt.light_pt[3];
        // RCLCPP_INFO_STREAM_THROTTLE(values->get_node()->get_logger(), *values->get_node()->get_clock(), 1e3, "[pnp] diff = " << diff);
        // float angle = abs(diff.y) <= std::numeric_limits<decltype(diff.y)>().epsilon() ? M_PI_2 : atan(diff.x / diff.y);

        // __tmp_debug.clear();
        // __tmp_debug.emplace_back(angle * Values::r2d);
        // {
        //     auto pitch = atan2(-R1(2, 0), sqrt(R1(0, 0) * R1(0, 0) + R1(1, 0) * R1(1, 0)));
        //     auto yaw = atan2(R1(1, 0) / cos(pitch), R1(0, 0) / cos(pitch));
        //     auto roll = atan2(R1(2, 1) / cos(pitch), R1(2, 2) / cos(pitch));
        //     __tmp_debug.emplace_back(pitch * Values::r2d);
        //     __tmp_debug.emplace_back(yaw * Values::r2d);
        //     __tmp_debug.emplace_back(roll * Values::r2d);
        // }
        // {
        //     auto pitch = atan2(-R2(2, 0), sqrt(R2(0, 0) * R2(0, 0) + R2(1, 0) * R2(1, 0)));
        //     auto yaw = atan2(R2(1, 0) / cos(pitch), R2(0, 0) / cos(pitch));
        //     auto roll = atan2(R2(2, 1) / cos(pitch), R2(2, 2) / cos(pitch));
        //     __tmp_debug.emplace_back(pitch * Values::r2d);
        //     __tmp_debug.emplace_back(yaw * Values::r2d);
        //     __tmp_debug.emplace_back(roll * Values::r2d);
        // }


        // if (std::abs(angle - angle1) < std::abs(angle - angle2)) {
        //     // rvec1, tvec1 是正确的解
        // trans(R1, tvec1, pose);
        // trans(R2, tvec2, other);
        // } else {
        //     // rvec2, tvec2 是正确的解
        //     trans(R1, tvec1, other);
        //     trans(R2, tvec2, pose);
        //     std::swap(err1, err2);
        // }

        // return true;
    }

    float PnPSolver::calculateDistanceToCenter(const cv::Point2f &image_point) {
        float cx = camera_matrix(0, 2);
        float cy = camera_matrix(1, 2);
        return cv::norm(image_point - cv::Point2f(cx, cy));
    }


    void PnPSolver::trans(const cv::Matx33d &rmat, const cv::Mat &tvec, geometry_msgs::msg::Pose &pose) {
        // Fill armor_msg with pose
        pose.position.x = tvec.at<double>(0);
        pose.position.y = tvec.at<double>(1);
        pose.position.z = tvec.at<double>(2);
        // rotation matrix to quaternion
        tf2::Matrix3x3 tf2_rotation_matrix(
                rmat(0, 0), rmat(0, 1), rmat(0, 2),
                rmat(1, 0), rmat(1, 1), rmat(1, 2),
                rmat(2, 0), rmat(2, 1), rmat(2, 2));
        tf2::Quaternion tf2_quaternion;//= tf2_quaternion.getIdentity();
        tf2_rotation_matrix.getRotation(tf2_quaternion);
        pose.orientation.x = tf2_quaternion.x();
        pose.orientation.y = tf2_quaternion.y();
        pose.orientation.z = tf2_quaternion.z();
        pose.orientation.w = tf2_quaternion.w();
        // RCLCPP_INFO(rclcpp::get_logger("pnp"), "%lf %lf %lf %lf %lf %lf",
        //             tvec.at<double>(0), tvec.at<double>(1), tvec.at<double>(2),
        //             rvec.at<double>(0), rvec.at<double>(1), rvec.at<double>(2));
    }
}// namespace rm_armor_finder