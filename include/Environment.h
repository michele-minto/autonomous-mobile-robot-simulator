#pragma once

#include <vector>

struct Obstacle {
    double x;
    double y;
    double width;
    double height;
};

class Environment {
public:
    Environment();

    void addObstacle(double x, double y, double width, double height);

    const std::vector<Obstacle>& getObstacles() const;

private:
    std::vector<Obstacle> obstacles;
};