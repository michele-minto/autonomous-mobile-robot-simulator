#include <cmath>
#include "EKF.h"

EKF::EKF() {

    // Initial estimated state: x, y, theta
    state << 0.0, 0.0, 0.0;

    // Initial state covariance
    P = Eigen::Matrix3d::Identity() * 0.01;

    // Process noise covariance
    Q = Eigen::Matrix3d::Identity() * 0.001;

    // Measurement noise covariance
    R = Eigen::Matrix2d::Identity() * 0.0225;
}

void EKF::predict(double v, double omega, double dt) {

    double theta = state(2);

    // State prediction
    state(0) += v * std::cos(theta) * dt;
    state(1) += v * std::sin(theta) * dt;
    state(2) += omega * dt;
    state(2) = std::atan2(std::sin(state(2)), std::cos(state(2)));

    // State Jacobian
    Eigen::Matrix3d F = Eigen::Matrix3d::Identity();

    F(0, 2) = -v * std::sin(theta) * dt;
    F(1, 2) =  v * std::cos(theta) * dt;

    // Covariance prediction
    P = F * P * F.transpose() + Q;
}

void EKF::update(double measuredX, double measuredY) {

    // Measurement matrix
    Eigen::Matrix<double, 2, 3> H;
    H << 1.0, 0.0, 0.0,
         0.0, 1.0, 0.0;

    // Measurement vector
    Eigen::Vector2d z;
    z << measuredX, measuredY;

    // Expected measurement
    Eigen::Vector2d zPredicted = H * state;

    // Innovation
    Eigen::Vector2d y = z - zPredicted;

    // Innovation covariance
    Eigen::Matrix2d S = H * P * H.transpose() + R;

    // Kalman Gain
    Eigen::Matrix<double, 3, 2> K =
        P * H.transpose() * S.inverse();

    // State correction
    state += K * y;

    // Covariance correction
    Eigen::Matrix3d I = Eigen::Matrix3d::Identity();
    Eigen::Matrix3d A = I - K * H;

    P = A * P * A.transpose() + K * R * K.transpose();
}

Eigen::Vector3d EKF::getState() const {
    return state;
}

Eigen::Matrix3d EKF::getCovariance() const {
    return P;
}
