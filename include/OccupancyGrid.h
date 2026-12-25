#pragma once
#include <string>
#include <vector>

class OccupancyGrid {
public:
    OccupancyGrid(
        double width,
        double height,
        double resolution
    );

    void setCell(int x, int y, int value);
    int getCell(int x, int y) const;

    bool worldToGrid(double worldX, double worldY, int& gridX, int& gridY) const;
    void markOccupied(double worldX, double worldY);
    void markFree(double worldX, double worldY);

    void integrateScan(
    double robotX,
    double robotY,
    double robotTheta,
    const std::vector<double>& scan,
    double maxRange
    );

    void saveToCSV(const std::string& filename) const;

private:
    double width;
    double height;
    double resolution;

    int numCellsX;
    int numCellsY;

    std::vector<int> grid;
};