#pragma once

#include <vector>
#include "OccupancyGrid.h"

struct GridPoint {
    int x;
    int y;

    bool operator==(const GridPoint& other) const {
    return x == other.x && y == other.y;
}
};

class PathPlanner {
public:
    PathPlanner();

    std::vector<GridPoint> findPath(
        const OccupancyGrid& grid,
        GridPoint start,
        GridPoint goal,
        int inflationRadius
    );
};