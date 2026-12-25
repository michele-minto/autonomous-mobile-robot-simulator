#pragma once

#include <vector>
#include "PathPlanner.h"

class PathFollower {
public:
    PathFollower(
        double lookaheadDistance,
        double maxLinearVelocity,
        double maxLateralAcceleration,
        double maxLongitudinalAcceleration,
        double maxAngularAcceleration
    );

    void computeControl(
        double robotX,
        double robotY,
        double robotTheta,
        const std::vector<GridPoint>& path,
        double resolution,
        double dt,
        double& linearVelocity,
        double& angularVelocity
    );

private:
    double lookaheadDistance;
    double maxLinearVelocity;
    double maxLateralAcceleration;
    double maxLongitudinalAcceleration;
    double previousLinearVelocity;
    double maxAngularAcceleration;
    double previousAngularVelocity;
};
