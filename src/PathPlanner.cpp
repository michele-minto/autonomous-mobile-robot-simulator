#include <cmath>
#include <limits>
#include <set>
#include <queue>
#include <unordered_map>
#include <algorithm>
#include "PathPlanner.h"

PathPlanner::PathPlanner() {
}

double heuristic(GridPoint a, GridPoint b) {
    double dx = a.x - b.x;
    double dy = a.y - b.y;

    return std::sqrt(dx * dx + dy * dy);
}

struct Node {
    GridPoint position;
    double gCost;
    double hCost;
    double fCost;
    GridPoint parent;
};

bool samePoint(GridPoint a, GridPoint b) {
    return a.x == b.x && a.y == b.y;
}

struct PointHash {
    std::size_t operator()(const GridPoint& p) const {
        return std::hash<int>()(p.x) ^
               (std::hash<int>()(p.y) << 1);
    }
};

bool isCellFree(
    const OccupancyGrid& grid,
    int x,
    int y,
    int inflationRadius
) {
    for (int dx = -inflationRadius; dx <= inflationRadius; ++dx) {
        for (int dy = -inflationRadius; dy <= inflationRadius; ++dy) {

            if (dx * dx + dy * dy >
                inflationRadius * inflationRadius) {
                continue;
            }

            if (grid.getCell(x + dx, y + dy) != 0) {
                return false;
            }
        }
    }

    return true;
}

std::vector<GridPoint> PathPlanner::findPath(
    const OccupancyGrid& grid,
    GridPoint start,
    GridPoint goal,
    int inflationRadius
) {

    // Validate start and goal
    if (!isCellFree(grid, start.x, start.y, inflationRadius) ||
        !isCellFree(grid, goal.x, goal.y, inflationRadius)) {
        return {};
    }
    
    // A* implementation
    const int dx[] = {-1, 0, 1, -1, 1, -1, 0, 1};
    const int dy[] = {-1, -1, -1, 0, 0, 1, 1, 1};

    auto compare = [](const Node& a, const Node& b) {
        return a.fCost > b.fCost;
    };

    std::priority_queue<
        Node,
        std::vector<Node>,
        decltype(compare)
    > openSet(compare);

    std::unordered_map<GridPoint, double, PointHash> gScores;
    std::unordered_map<GridPoint, GridPoint, PointHash> parents;

    std::unordered_map<GridPoint, bool, PointHash> closedSet;

    gScores[start] = 0.0;

    Node startNode{
        start,
        0.0,
        heuristic(start, goal),
        heuristic(start, goal),
        start
    };

    openSet.push(startNode);

    while (!openSet.empty()) {

        Node current = openSet.top();
        openSet.pop();

        if (closedSet[current.position]) {
            continue;
        }

        closedSet[current.position] = true;

        if (samePoint(current.position, goal)) {

            std::vector<GridPoint> path;
            GridPoint point = goal;

            while (!samePoint(point, start)) {
                path.push_back(point);
                point = parents[point];
            }

            path.push_back(start);

            std::reverse(path.begin(), path.end());

            return path;
        }

        for (int i = 0; i < 8; ++i) {

            GridPoint neighbor{
                current.position.x + dx[i],
                current.position.y + dy[i]
            };

            // Prevent diagonal corner-cutting
            if (dx[i] != 0 && dy[i] != 0) {
            
                if (!isCellFree(
                        grid,
                        current.position.x + dx[i],
                        current.position.y,
                        inflationRadius
                    ) ||
                    !isCellFree(
                        grid,
                        current.position.x,
                        current.position.y + dy[i],
                        inflationRadius
                    )) {
                    continue;
                }
            }

            // Obstacle inflation
            if (!isCellFree(
                    grid,
                    neighbor.x,
                    neighbor.y,
                    inflationRadius
                )) {
                continue;
            }

            if (closedSet[neighbor]) {
                continue;
            }

            double movementCost =
                (dx[i] != 0 && dy[i] != 0)
                ? std::sqrt(2.0)
                : 1.0;

            double tentativeG =
                gScores[current.position] + movementCost;

            if (!gScores.count(neighbor) ||
                tentativeG < gScores[neighbor]) {

                gScores[neighbor] = tentativeG;
                parents[neighbor] = current.position;

                double h = heuristic(neighbor, goal);

                Node neighborNode{
                    neighbor,
                    tentativeG,
                    h,
                    tentativeG + h,
                    current.position
                };

                openSet.push(neighborNode);
            }
        }
    }

    return {};
}
