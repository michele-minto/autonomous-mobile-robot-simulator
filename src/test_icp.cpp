#include <iostream>
#include <vector>
#include <cmath>
#include <random>

#include <Eigen/Dense>

#include "ICP.h"

int main() {

    std::vector<Eigen::Vector2d> source;
    std::vector<Eigen::Vector2d> target;

    std::default_random_engine generator(42);
    std::normal_distribution<double> noise(0.0, 0.01);

    // --------------------------------------------------
    // 1. Generate environment geometry
    // --------------------------------------------------

    // Horizontal wall
    for (int i = 0; i < 50; ++i) {
        double x = 0.1 * i;
        source.emplace_back(x, 0.0);
    }

    // Vertical wall
    for (int i = 0; i < 40; ++i) {
        double y = 0.1 * i;
        source.emplace_back(0.0, y);
    }

    // First obstacle
    for (int i = 0; i < 20; ++i) {
        double x = 1.0 + 0.05 * i;
        source.emplace_back(x, 1.0);
    }

    // Second obstacle
    for (int i = 0; i < 20; ++i) {
        double y = 1.0 + 0.05 * i;
        source.emplace_back(2.0, y);
    }

    // Third obstacle
    for (int i = 0; i < 20; ++i) {
        double x = 0.5 + 0.05 * i;
        source.emplace_back(x, 2.0);
    }

    // --------------------------------------------------
    // 2. Generate transformed target cloud
    // --------------------------------------------------

    double trueAngle = 0.05;

    Eigen::Matrix2d trueRotation;
    trueRotation <<
        std::cos(trueAngle), -std::sin(trueAngle),
        std::sin(trueAngle),  std::cos(trueAngle);

    Eigen::Vector2d trueTranslation(0.1, -0.05);

    for (const auto& point : source) {

        Eigen::Vector2d transformed =
            trueRotation * point + trueTranslation;

        transformed(0) += noise(generator);
        transformed(1) += noise(generator);

        target.push_back(transformed);
    }

    // --------------------------------------------------
    // 3. Estimate transformation
    // --------------------------------------------------

    ICP icp;

    Eigen::Matrix2d estimatedRotation;
    Eigen::Vector2d estimatedTranslation;

    bool success = icp.estimateTransform(
        source,
        target,
        estimatedRotation,
        estimatedTranslation,
        Eigen::Matrix2d::Identity(),
        Eigen::Vector2d::Zero()
    );

    std::cout << "\n===== ICP ENVIRONMENT TEST =====\n";

    if (!success) {
        std::cout << "ICP failed.\n";
        return 1;
    }

    double estimatedAngle = std::atan2(
        estimatedRotation(1, 0),
        estimatedRotation(0, 0)
    );

    double rotationError =
        std::abs(trueAngle - estimatedAngle);

    double translationError =
        (trueTranslation - estimatedTranslation).norm();

    std::cout << "Number of points: "
              << source.size() << "\n";

    std::cout << "True angle: "
              << trueAngle << " rad\n";

    std::cout << "Estimated angle: "
              << estimatedAngle << " rad\n";

    std::cout << "\nTrue translation:\n"
              << trueTranslation << "\n";

    std::cout << "\nEstimated translation:\n"
              << estimatedTranslation << "\n";

    std::cout << "\nRotation error: "
              << rotationError << " rad\n";

    std::cout << "Translation error: "
              << translationError << " m\n";

    return 0;
}
