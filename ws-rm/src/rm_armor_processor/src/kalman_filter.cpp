#include "rm_armor_processor/kalman_filter.hpp"
KalmanFilter1D::KalmanFilter1D(double dt, double process_noise, double measurement_noise) {
    F_ << 1, dt,
            0, 1;
    H_ << 1, 0;
    Q_ = Eigen::Matrix2d::Identity() * process_noise;
    R_ = Eigen::Matrix<double, 1, 1>::Constant(measurement_noise);
    x_ = Eigen::Vector2d::Zero();
    P_ = Eigen::Matrix2d::Identity();
}
void KalmanFilter1D::predict() {
    x_ = F_ * x_;
    P_ = F_ * P_ * F_.transpose() + Q_;
}
void KalmanFilter1D::update(double z) {
    Eigen::Matrix<double, 1, 1> z_vec;
    z_vec << z;
    Eigen::Matrix<double, 1, 1> y = z_vec - H_ * x_;
    Eigen::Matrix<double, 1, 1> S = H_ * P_ * H_.transpose() + R_;
    Eigen::Matrix<double, 2, 1> K = P_ * H_.transpose() * S.inverse();
    x_ = x_ + K * y;
    P_ = (Eigen::Matrix2d::Identity() - K * H_) * P_;
}
double KalmanFilter1D::getFiletereValue() const {
    return x_(0);
}