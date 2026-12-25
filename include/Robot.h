#ifndef ROBOT_H
#define ROBOT_H

class Robot {
public:
    // Robot state
    double x;
    double y;
    double theta;

    // Robot velocities
    double v;
    double omega;

    // Parameters
    double wheelRadius;
    double wheelDistance;

    // Constructor
    Robot();

    // Update robot state
    void update(double dt);

    // Update odometry
    void updateOdometry(double deltaPhiLeft, double deltaPhiRight, double dt);

    // Set wheel velocities
    void setWheelVelocities(
        double vLeft,
        double vRight,
        double wheelDistance
    );
};

#endif
