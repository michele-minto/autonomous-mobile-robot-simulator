#include "Robot.h"
#include <cmath>

Robot::Robot()
    : x(0.0), y(0.0), theta(0.0),
      v(0.0), omega(0.0),
      wheelRadius(0.1), wheelDistance(0.5) {
}

void Robot::setWheelVelocities(
    double vLeft,
    double vRight,
    double wheelDistance
) {
    v = (vRight + vLeft) / 2.0;
    omega = (vRight - vLeft) / wheelDistance;
}

void Robot::update(double dt) {
    x += v * std::cos(theta) * dt;
    y += v * std::sin(theta) * dt;
    theta += omega * dt;
}

void Robot::updateOdometry(
    double deltaPhiLeft,
    double deltaPhiRight,
    double dt
) {
    // Convert wheel rotation into traveled distance
    double deltaSLeft = wheelRadius * deltaPhiLeft;
    double deltaSRight = wheelRadius * deltaPhiRight;

    // Calculate robot displacement
    double deltaS = (deltaSRight + deltaSLeft) / 2.0;

    // Calculate angular displacement
    double deltaTheta = (deltaSRight - deltaSLeft) / wheelDistance;

    // Update robot pose
    x += deltaS * std::cos(theta + deltaTheta / 2.0);
    y += deltaS * std::sin(theta + deltaTheta / 2.0);
    theta += deltaTheta;
}