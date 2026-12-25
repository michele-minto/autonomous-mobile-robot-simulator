#pragma once

#include <vector>
#include <Eigen/Dense>

class ICP {
public:
    ICP();

    // Convert LiDAR ranges into 2D Cartesian points
    std::vector<Eigen::Vector2d> scanToPointCloud(
        const std::vector<double>& scan,
        double angleIncrement,
        double maxRange
    );

    // Estimate transformation between two point clouds
    bool estimateTransform(
        const std::vector<Eigen::Vector2d>& source,
        const std::vector<Eigen::Vector2d>& target,
        Eigen::Matrix2d& rotation,
        Eigen::Vector2d& translation,
        const Eigen::Matrix2d& initialRotation,
        const Eigen::Vector2d& initialTranslation
    );

private:
    int maxIterations;
    double maxCorrespondenceDistance;
    double convergenceThreshold;
};
