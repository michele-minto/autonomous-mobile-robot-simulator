#include "Lidar.h"
#include <algorithm>
#include <cmath>
#include <limits>
#include <random>

Lidar::Lidar(double maxRange, int numRays)
    : maxRange(maxRange), numRays(numRays) {
}

std::vector<double> Lidar::scan(
    double robotX,
    double robotY,
    double robotTheta,
    const Environment& environment
) {
    std::vector<double> distances;

    static std::default_random_engine generator(42);
    static std::normal_distribution<double> noise(0.0, 0.02);

    const double twoPi = 2.0 * M_PI;
    const double stepSize = 0.02;

    for (int i = 0; i < numRays; i++) {

        double angle = robotTheta + twoPi * i / numRays;

        double rayX = std::cos(angle);
        double rayY = std::sin(angle);

        double distance = 0.0;
        bool obstacleDetected = false;

        while (distance < maxRange) {

            double x = robotX + distance * rayX;
            double y = robotY + distance * rayY;

            for (const Obstacle& obstacle : environment.getObstacles()) {

                if (x >= obstacle.x &&
                    x <= obstacle.x + obstacle.width &&
                    y >= obstacle.y &&
                    y <= obstacle.y + obstacle.height) {

                    obstacleDetected = true;
                    break;
                }
            }

            if (obstacleDetected) {
                break;
            }

            distance += stepSize;
        }

        if (obstacleDetected) {
            distance += noise(generator);

            distance = std::clamp(distance, 0.0, maxRange);
        }

        distances.push_back(
            obstacleDetected ? distance : maxRange
        );
    }

    return distances;
}