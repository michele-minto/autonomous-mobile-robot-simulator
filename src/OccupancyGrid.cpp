#include <cmath>
#include <algorithm>
#include <fstream>
#include "OccupancyGrid.h"

OccupancyGrid::OccupancyGrid(
    double width,
    double height,
    double resolution
)
    : width(width),
      height(height),
      resolution(resolution)
{
    numCellsX = static_cast<int>(width / resolution);
    numCellsY = static_cast<int>(height / resolution);

    grid.resize(numCellsX * numCellsY, -1);
}

void OccupancyGrid::setCell(int x, int y, int value) {
    if (x < 0 || x >= numCellsX ||
        y < 0 || y >= numCellsY) {
        return;
    }

    grid[y * numCellsX + x] = value;
}

int OccupancyGrid::getCell(int x, int y) const {
    if (x < 0 || x >= numCellsX ||
        y < 0 || y >= numCellsY) {
        return -1;
    }

    return grid[y * numCellsX + x];
}

bool OccupancyGrid::worldToGrid(
    double worldX,
    double worldY,
    int& gridX,
    int& gridY
) const {

    gridX = static_cast<int>(worldX / resolution);
    gridY = static_cast<int>(worldY / resolution);

    if (gridX < 0 || gridX >= numCellsX ||
        gridY < 0 || gridY >= numCellsY) {
        return false;
    }

    return true;
}

void OccupancyGrid::markOccupied(double worldX, double worldY) {
    int gridX;
    int gridY;

    if (worldToGrid(worldX, worldY, gridX, gridY)) {
        setCell(gridX, gridY, 1);
    }
}

void OccupancyGrid::markFree(double worldX, double worldY) {
    int gridX;
    int gridY;

    if (worldToGrid(worldX, worldY, gridX, gridY)) {
        if (getCell(gridX, gridY) != 1) {
            setCell(gridX, gridY, 0);
        }
    }
}

void OccupancyGrid::integrateScan(
    double robotX,
    double robotY,
    double robotTheta,
    const std::vector<double>& scan,
    double maxRange
) {
    const double twoPi = 2.0 * M_PI;

    for (std::size_t i = 0; i < scan.size(); i++) {

        double angle = robotTheta + twoPi * i / scan.size();

        double distance = scan[i];

        double endX = robotX + distance * std::cos(angle);
        double endY = robotY + distance * std::sin(angle);

        double stepSize = resolution / 2.0;

        for (double d = 0.0; d < distance; d += stepSize) {

            double x = robotX + d * std::cos(angle);
            double y = robotY + d * std::sin(angle);

            markFree(x, y);
        }

        if (distance < maxRange) {
            markOccupied(endX, endY);
        }
    }
}

void OccupancyGrid::saveToCSV(const std::string& filename) const {
    std::ofstream file(filename);

    for (int y = 0; y < numCellsY; y++) {
        for (int x = 0; x < numCellsX; x++) {
            file << getCell(x, y);

            if (x < numCellsX - 1) {
                file << ",";
            }
        }

        file << "\n";
    }

    file.close();
}
