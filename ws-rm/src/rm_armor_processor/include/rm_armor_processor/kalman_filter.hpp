#include <Eigen/Dense>
class KalmanFilter1D {
public:
    KalmanFilter1D(double dt, double process_noise, double measurement_noise);
    void predict();
    void update(double z);
    double getFiletereValue() const;

private:
    Eigen::Vector2d x_;            // [omega, accel]
    Eigen::Matrix2d P_;            // Covariance
    Eigen::Matrix2d F_;            // Transition
    Eigen::Matrix<double, 1, 2> H_;// Observation
    Eigen::Matrix2d Q_;            // Process noise
    Eigen::Matrix<double, 1, 1> R_;// Measurement noise
};