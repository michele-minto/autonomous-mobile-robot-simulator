#pragma once

#include <Eigen/Dense>

class EKF {
public:
    EKF();

    void predict(double v, double omega, double dt);
    void update(double measuredX, double measuredY);

    Eigen::Vector3d getState() const;
    Eigen::Matrix3d getCovariance() const;

private:
    // Estimated robot state: x, y, theta
    Eigen::Vector3d state;

    // State covariance matrix
    Eigen::Matrix3d P;

    // Process noise covariance
    Eigen::Matrix3d Q;

    // Measurement noise covariance
    Eigen::Matrix2d R;
};