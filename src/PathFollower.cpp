#include "PathFollower.h"

#include <cmath>
#include <algorithm>
#include <limits>

PathFollower::PathFollower(
    double lookaheadDistance,
    double maxLinearVelocity,
    double maxLateralAcceleration,
    double maxLongitudinalAcceleration,
    double maxAngularAcceleration
)
    : lookaheadDistance(lookaheadDistance),
      maxLinearVelocity(maxLinearVelocity),
      maxLateralAcceleration(maxLateralAcceleration),
      maxLongitudinalAcceleration(maxLongitudinalAcceleration),
      maxAngularAcceleration(maxAngularAcceleration),
      previousLinearVelocity(0.0),
      previousAngularVelocity(0.0) {
}

void PathFollower::computeControl(
    double robotX,
    double robotY,
    double robotTheta,
    const std::vector<GridPoint>& path,
    double resolution,
    double dt,
    double& linearVelocity,
    double& angularVelocity
) {
    linearVelocity = 0.0;
    angularVelocity = 0.0;

    if (path.empty() || dt <= 0.0) {
        return;
    }

    // Find the closest waypoint
    int closestIndex = 0;
    double minDistance = std::numeric_limits<double>::max();

    for (int i = 0; i < static_cast<int>(path.size()); ++i) {
        double x = (path[i].x + 0.5) * resolution;
        double y = (path[i].y + 0.5) * resolution;

        double dx = x - robotX;
        double dy = y - robotY;

        double distance = std::sqrt(dx * dx + dy * dy);

        if (distance < minDistance) {
            minDistance = distance;
            closestIndex = i;
        }
    }

    // Find lookahead point
    GridPoint target = path.back();

    for (int i = closestIndex; i < static_cast<int>(path.size()); ++i) {
        double x = (path[i].x + 0.5) * resolution;
        double y = (path[i].y + 0.5) * resolution;

        double dx = x - robotX;
        double dy = y - robotY;

        double distance = std::sqrt(dx * dx + dy * dy);

        if (distance >= lookaheadDistance) {
            target = path[i];
            break;
        }
    }

    // Convert target to world coordinates
    double targetX = (target.x + 0.5) * resolution;
    double targetY = (target.y + 0.5) * resolution;

    // Transform target into robot coordinates
    double dx = targetX - robotX;
    double dy = targetY - robotY;

    double localX =
        std::cos(robotTheta) * dx +
        std::sin(robotTheta) * dy;

    double localY =
        -std::sin(robotTheta) * dx +
        std::cos(robotTheta) * dy;

    // Pure Pursuit curvature
    double distanceSquared =
        localX * localX + localY * localY;

    if (distanceSquared < 1e-6) {
        previousLinearVelocity = 0.0;
        return;
    }

    double curvature =
        2.0 * localY / distanceSquared;

    // Adaptive velocity based on lateral acceleration
    double desiredVelocity;

    if (std::abs(curvature) < 1e-6) {
        desiredVelocity = maxLinearVelocity;
    }
    else {
        double curvatureVelocity = std::sqrt(
            maxLateralAcceleration / std::abs(curvature)
        );

        desiredVelocity = std::min(
            maxLinearVelocity,
            curvatureVelocity
        );
    }

    // Longitudinal acceleration limit
    double maxVelocityChange =
        maxLongitudinalAcceleration * dt;

    linearVelocity = std::clamp(
        desiredVelocity,
        std::max(0.0, previousLinearVelocity - maxVelocityChange),
        previousLinearVelocity + maxVelocityChange
    );

    previousLinearVelocity = linearVelocity;

    // Desired angular velocity
    double desiredAngularVelocity = linearVelocity * curvature;

    // Angular acceleration limit
    double angularAccelerationSafetyFactor = 0.999;

    double maxAngularVelocityChange = maxAngularAcceleration * angularAccelerationSafetyFactor * dt;

    angularVelocity = std::clamp(
        desiredAngularVelocity,
        previousAngularVelocity - maxAngularVelocityChange,
        previousAngularVelocity + maxAngularVelocityChange
    );

    previousAngularVelocity = angularVelocity;
}
