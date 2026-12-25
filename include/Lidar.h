#pragma once

#include <vector>
#include "Environment.h"

class Lidar {
public:
    Lidar(double maxRange, int numRays);

    std::vector<double> scan(
        double robotX,
        double robotY,
        double robotTheta,
        const Environment& environment
    );

private:
    double maxRange;
    int numRays;
};