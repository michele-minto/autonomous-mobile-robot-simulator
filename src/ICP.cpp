#include "ICP.h"

#include <limits>
#include <cmath>
#include <Eigen/SVD>

ICP::ICP()
    : maxIterations(50),
      maxCorrespondenceDistance(3.0),
      convergenceThreshold(1e-8) {
}

std::vector<Eigen::Vector2d> ICP::scanToPointCloud(
    const std::vector<double>& scan,
    double angleIncrement,
    double maxRange
) {
    std::vector<Eigen::Vector2d> points;

    for (size_t i = 0; i < scan.size(); ++i) {

        double distance = scan[i];

        // Ignore invalid and maximum-range measurements
        if (!std::isfinite(distance) ||
            distance <= 0.0 ||
            distance >= maxRange) {
            continue;
        }

        double angle = i * angleIncrement;

        double x = distance * std::cos(angle);
        double y = distance * std::sin(angle);

        points.emplace_back(x, y);
    }

    return points;
}

bool ICP::estimateTransform(
    const std::vector<Eigen::Vector2d>& source,
    const std::vector<Eigen::Vector2d>& target,
    Eigen::Matrix2d& rotation,
    Eigen::Vector2d& translation,
    const Eigen::Matrix2d& initialRotation,
    const Eigen::Vector2d& initialTranslation
) {

    if (source.size() < 3 || target.size() < 3) {
        return false;
    }

    rotation = initialRotation;
    translation = initialTranslation;

    double previousError =
        std::numeric_limits<double>::max();

    for (int iteration = 0;
         iteration < maxIterations;
         ++iteration) {

        std::vector<Eigen::Vector2d> sourcePoints;
        std::vector<Eigen::Vector2d> targetPoints;

        // Find reciprocal nearest-neighbor correspondences
        for (const auto& point : source) {
        
            Eigen::Vector2d transformed =
                rotation * point + translation;
        
            double minDistanceSquared =
                maxCorrespondenceDistance *
                maxCorrespondenceDistance;
        
            int bestTargetIndex = -1;
        
            // Source -> Target
            for (int j = 0; j < static_cast<int>(target.size()); ++j) {
            
                double distanceSquared =
                    (transformed - target[j]).squaredNorm();
            
                if (distanceSquared < minDistanceSquared) {
                    minDistanceSquared = distanceSquared;
                    bestTargetIndex = j;
                }
            }
        
            if (bestTargetIndex < 0) {
                continue;
            }
        
            // Target -> Source (reciprocal check)
            double reverseMinDistance =
                std::numeric_limits<double>::max();
        
            int bestSourceIndex = -1;
        
            for (int k = 0; k < static_cast<int>(source.size()); ++k) {
            
                Eigen::Vector2d candidate =
                    rotation * source[k] + translation;
            
                double distanceSquared =
                    (target[bestTargetIndex] - candidate).squaredNorm();
            
                if (distanceSquared < reverseMinDistance) {
                    reverseMinDistance = distanceSquared;
                    bestSourceIndex = k;
                }
            }
        
            // Keep only reciprocal correspondences
            if (bestSourceIndex >= 0 &&
                (source[bestSourceIndex] - point).squaredNorm() < 1e-12) {
                
                sourcePoints.push_back(point);
                targetPoints.push_back(target[bestTargetIndex]);
            }
        }

        // Calculate centroids
        Eigen::Vector2d sourceCentroid =
            Eigen::Vector2d::Zero();

        Eigen::Vector2d targetCentroid =
            Eigen::Vector2d::Zero();

        for (size_t i = 0; i < sourcePoints.size(); ++i) {
            sourceCentroid += sourcePoints[i];
            targetCentroid += targetPoints[i];
        }

        sourceCentroid /= sourcePoints.size();
        targetCentroid /= targetPoints.size();

        // Calculate covariance matrix
        Eigen::Matrix2d H =
            Eigen::Matrix2d::Zero();

        for (size_t i = 0; i < sourcePoints.size(); ++i) {

            Eigen::Vector2d p =
                sourcePoints[i] - sourceCentroid;

            Eigen::Vector2d q =
                targetPoints[i] - targetCentroid;

            H += p * q.transpose();
        }

        // Singular Value Decomposition
        Eigen::JacobiSVD<Eigen::Matrix2d> svd(
            H,
            Eigen::ComputeFullU |
            Eigen::ComputeFullV
        );

        Eigen::Matrix2d U = svd.matrixU();
        Eigen::Matrix2d V = svd.matrixV();

        Eigen::Matrix2d correction =
            Eigen::Matrix2d::Identity();

        if ((V * U.transpose()).determinant() < 0.0) {
            correction(1, 1) = -1.0;
        }

        // Absolute rotation and translation
        Eigen::Matrix2d newRotation =
            V * correction * U.transpose();

        Eigen::Vector2d newTranslation =
            targetCentroid -
            newRotation * sourceCentroid;

        // Calculate alignment error
        double error = 0.0;

        for (size_t i = 0; i < sourcePoints.size(); ++i) {

            Eigen::Vector2d transformed =
                newRotation * sourcePoints[i] +
                newTranslation;

            error +=
                (transformed - targetPoints[i]).squaredNorm();
        }

        error /= sourcePoints.size();

        // Update transformation
        rotation = newRotation;
        translation = newTranslation;

        // Check convergence
        if (std::abs(previousError - error) <
            convergenceThreshold) {
            break;
        }

        previousError = error;
    }

    return true;
}
