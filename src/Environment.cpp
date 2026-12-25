#include "Environment.h"

Environment::Environment() {
}

void Environment::addObstacle(
    double x,
    double y,
    double width,
    double height
) {
    obstacles.push_back({x, y, width, height});
}

const std::vector<Obstacle>& Environment::getObstacles() const {
    return obstacles;
}

