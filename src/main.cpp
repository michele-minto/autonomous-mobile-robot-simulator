#include <iostream>
#include <fstream>
#include <iomanip>
#include <random>
#include <vector>
#include <numeric>
#include <algorithm>
#include <cmath>
#include <string>
#include "Robot.h"
#include "Environment.h"
#include "Lidar.h"
#include "OccupancyGrid.h"
#include "EKF.h"
#include "PathPlanner.h"
#include "PathFollower.h"
#include "ICP.h"

int main() {

    // A* test
    OccupancyGrid testGrid(10.0, 10.0, 0.1);

    // Initialize all cells as free
    for (int x = 0; x < 100; ++x) {
        for (int y = 0; y < 100; ++y) {
            testGrid.setCell(x, y, 0);
        }
    }

    // Creiamo un ostacolo verticale
    for (int y = 20; y < 80; ++y) {
        testGrid.setCell(50, y, 1);
    }

    // Lasciamo un'apertura nell'ostacolo
    for (int y = 65; y < 75; ++y) {
        testGrid.setCell(50, y, 0);
    }

    PathPlanner planner;

    GridPoint start{20, 50};
    GridPoint goal{80, 50};

    std::vector<GridPoint> path =
        planner.findPath(testGrid, start, goal, 3);

    std::cout << "A* path length: "
              << path.size() << std::endl;

    std::ofstream pathFile("astar_path.csv");

    pathFile << "x,y\n";

    for (const auto& point : path) {
        pathFile << point.x << "," << point.y << "\n";
    }

    pathFile.close();

    if (path.empty()) {
        std::cout << "No path found!" << std::endl;
    }

    // Test invalid goal
    GridPoint invalidGoal{50, 50};
    
    std::vector<GridPoint> invalidPath =
        planner.findPath(testGrid, start, invalidGoal, 3);
    
    std::cout << "Valid path length: " << path.size() << std::endl;
    std::cout << "Invalid path length: " << invalidPath.size() << std::endl;

    // ==========================================
    // PURE PURSUIT NAVIGATION TEST
    // ==========================================

    if (!path.empty()) {

        Robot navigationRobot;

        // Initial robot pose: center of start cell
        const double resolution = 0.1;

        navigationRobot.x = (start.x + 0.5) * resolution;
        navigationRobot.y = (start.y + 0.5) * resolution;
        navigationRobot.theta = 0.0;

        // Pure Pursuit controller
        PathFollower follower(0.5, 0.5, 0.05, 0.2, 0.5);

        // Navigation parameters
        const double navigationDt = 0.1;
        const double goalTolerance = 0.15;
        const int maxNavigationSteps = 2000;

        // Goal position in meters
        double goalX = (goal.x + 0.5) * resolution;
        double goalY = (goal.y + 0.5) * resolution;

        std::ofstream navigationFile("navigation_trajectory.csv");

        navigationFile << "time,x,y,theta,velocity,angular_velocity\n";

        navigationFile << "0,"
               << navigationRobot.x << ","
               << navigationRobot.y << ","
               << navigationRobot.theta
               << ",0,0\n";

        bool goalReached = false;

        for (int i = 0; i < maxNavigationSteps; ++i) {

            double distanceToGoal = std::sqrt(
                std::pow(goalX - navigationRobot.x, 2) +
                std::pow(goalY - navigationRobot.y, 2)
            );

            if (distanceToGoal < goalTolerance) {
                goalReached = true;
                break;
            }

            double linearVelocity;
            double angularVelocity;

            // Compute Pure Pursuit control
            follower.computeControl(
                navigationRobot.x,
                navigationRobot.y,
                navigationRobot.theta,
                path,
                resolution,
                navigationDt,
                linearVelocity,
                angularVelocity
            );

            navigationFile << (i + 1) * navigationDt << ","
               << navigationRobot.x << ","
               << navigationRobot.y << ","
               << navigationRobot.theta << ","
               << linearVelocity << ","
               << angularVelocity << "\n";

            // Convert body velocities into wheel velocities
            double vLeft = linearVelocity -
                angularVelocity * navigationRobot.wheelDistance / 2.0;

            double vRight = linearVelocity +
                angularVelocity * navigationRobot.wheelDistance / 2.0;

            // Move robot
            navigationRobot.setWheelVelocities(
                vLeft,
                vRight,
                navigationRobot.wheelDistance
            );

            navigationRobot.update(navigationDt);
        }

        navigationFile.close();

        double finalDistance = std::sqrt(
            std::pow(goalX - navigationRobot.x, 2) +
            std::pow(goalY - navigationRobot.y, 2)
        );

        std::cout << "\n===== PURE PURSUIT NAVIGATION =====\n";
        std::cout << "Goal reached: "
                  << (goalReached ? "YES" : "NO") << "\n";
        std::cout << "Final distance to goal: "
                  << finalDistance << " m\n";
        std::cout << "Final position: "
                  << navigationRobot.x << ", "
                  << navigationRobot.y << "\n";
        std::cout << "Trajectory saved to navigation_trajectory.csv\n";
    }

    Environment environment;

    environment.addObstacle(2.0, 3.0, 1.0, 0.5);
    environment.addObstacle(5.0, 2.0, 1.5, 1.0);
    environment.addObstacle(4.0, 6.0, 0.5, 2.0);

    Lidar lidar(8.0, 360);

    OccupancyGrid map(10.0, 10.0, 0.1);
    OccupancyGrid odometryMap(10.0, 10.0, 0.1);

    const int numSimulations = 1;
    const double simulationDuration = 10.0; // seconds
    const double dt = 0.1;                  // time step
    const int simulationSteps = static_cast<int>(simulationDuration / dt);

    const int numScenarios = 1;

    const double straightSpeed = 1.0;
    const double slowWheelSpeed = 0.5;
    const double fastWheelSpeed = 1.0;

    for (int scenario = 0; scenario < numScenarios; scenario++) {

        std::vector<double> finalErrors;
        finalErrors.reserve(numSimulations);

        std::vector<double> finalEfkErrors;

        std::vector<std::vector<double>> errorsOverTime(
        numSimulations,
        std::vector<double>(simulationSteps, 0.0)
        );

        std::vector<std::vector<double>> ekfErrorsOverTime(
        numSimulations,
        std::vector<double>(simulationSteps, 0.0)
        );

        std::ofstream file;

        for (int sim = 0; sim < numSimulations; sim++) {
            Robot robot;
            Robot odometry;
            EKF ekf;
            ICP icp;

            double icpX = 0.0;
            double icpY = 0.0;
            double icpTheta = 0.0;

            double previousOdomX = odometry.x;
            double previousOdomY = odometry.y;
            double previousOdomTheta = odometry.theta;

            std::vector<Eigen::Vector2d> previousPointCloud;
            bool hasPreviousScan = false;

            std::default_random_engine generator(123 + sim); // Seed for reproducibility
            std::normal_distribution<double> noise(0.0, 0.02);
            std::normal_distribution<double> gpsNoise(0.0, 0.15);

            if (sim == 0) {
                std::string filename = "trajectory_" + std::to_string(scenario) + ".csv";
            
                file.open(filename);
            
                if (!file.is_open()) {
                    std::cerr << "Error: cannot create " << filename << "\n";
                    return 1;
                }
            
                file << "time,x,y,theta,odom_x,odom_y,odom_theta,"
                        "ekf_x,ekf_y,ekf_theta,icp_x,icp_y,icp_theta,"
                        "odom_error,ekf_error,icp_error,icp_angle_error\n";
                file << std::fixed << std::setprecision(6);
            }

            std::ofstream lidarFile;

            if (scenario == 0 && sim == 0) {
                lidarFile.open("lidar_scan.csv");
                lidarFile << "time,robot_x,robot_y,robot_theta,angle,distance\n";
            }

            // Simulation loop
            for (int i = 0; i < simulationSteps; i++) {

                double time = (i + 1) * dt;

                double vLeft;
                double vRight;

                if (scenario == 0) {
                    // Scenario 0: straight
                    vLeft = straightSpeed;
                    vRight = straightSpeed;
                }
                else if (scenario == 1) {
                    // Scenario 1: constant left turn
                    vLeft = slowWheelSpeed;
                    vRight = fastWheelSpeed;
                }
                else {
                    // Scenario 2: straight + left turn
                    if (time < 5.0) {
                        vLeft = straightSpeed;
                        vRight = straightSpeed;
                    }
                    else {
                        vLeft = slowWheelSpeed;
                        vRight = fastWheelSpeed;
                    }
                }

                robot.setWheelVelocities(vLeft, vRight, robot.wheelDistance);
                robot.update(dt);

                // Simulate wheel encoder measurements
                double deltaPhiLeft = (vLeft / robot.wheelRadius) * dt;
                double deltaPhiRight = (vRight / robot.wheelRadius) * dt;

                // Add measurement noise
                deltaPhiLeft += noise(generator);
                deltaPhiRight += noise(generator);

                // Estimate robot position using odometry
                odometry.updateOdometry(deltaPhiLeft, deltaPhiRight, dt);

                // EKF prediction using odometry measurements
                double vOdom = (robot.wheelRadius * deltaPhiLeft +
                                robot.wheelRadius * deltaPhiRight) / (2.0 * dt);
                
                double omegaOdom = (robot.wheelRadius * deltaPhiRight -
                                    robot.wheelRadius * deltaPhiLeft) /
                                   (robot.wheelDistance * dt);
                
                ekf.predict(vOdom, omegaOdom, dt);

                // Simulated GPS measurement every 10 steps
                if (i % 10 == 0) {
                    double measuredX = robot.x + gpsNoise(generator);
                    double measuredY = robot.y + gpsNoise(generator);
                
                    ekf.update(measuredX, measuredY);
                }

                Eigen::Vector3d ekfState = ekf.getState();

                // LiDAR scan using current robot pose
                std::vector<double> scan = lidar.scan(
                    robot.x,
                    robot.y,
                    robot.theta,
                    environment
                );

                // Convert current LiDAR scan into a point cloud
                double angleIncrement = 2.0 * M_PI / scan.size();

                std::vector<Eigen::Vector2d> currentPointCloud =
                    icp.scanToPointCloud(scan, angleIncrement, 8.0);

                if (!hasPreviousScan) {
                    icpX = odometry.x;
                    icpY = odometry.y;
                    icpTheta = odometry.theta;
                }

                // Compare consecutive scans
                if (hasPreviousScan) {

                    Eigen::Matrix2d previousRotation;
                    previousRotation <<
                        std::cos(previousOdomTheta), -std::sin(previousOdomTheta),
                        std::sin(previousOdomTheta),  std::cos(previousOdomTheta);

                    Eigen::Matrix2d currentRotation;
                    currentRotation <<
                        std::cos(odometry.theta), -std::sin(odometry.theta),
                        std::sin(odometry.theta),  std::cos(odometry.theta);

                    // Initial rotation: previous frame -> current frame
                    Eigen::Matrix2d initialRotation =
                        currentRotation.transpose() * previousRotation;

                    Eigen::Vector2d previousPosition(
                        previousOdomX,
                        previousOdomY
                    );
                
                    Eigen::Vector2d currentPosition(
                        odometry.x,
                        odometry.y
                    );
                
                    // Initial translation: previous frame -> current frame
                    Eigen::Vector2d initialTranslation =
                        currentRotation.transpose() *
                        (previousPosition - currentPosition);
                
                    Eigen::Matrix2d rotation;
                    Eigen::Vector2d translation;
                
                    bool success = icp.estimateTransform(
                        previousPointCloud,
                        currentPointCloud,
                        rotation,
                        translation,
                        initialRotation,
                        initialTranslation
                    );
                
                    if (success) {
                        double estimatedAngle = std::atan2(
                            rotation(1, 0),
                            rotation(0, 0)
                        );

                        double initialAngle = std::atan2(
                            initialRotation(1, 0),
                            initialRotation(0, 0)
                        );

                        // Difference between ICP and odometry estimates
                        double translationDifference =
                            (translation - initialTranslation).norm();

                        double angleDifference = std::atan2(
                            std::sin(estimatedAngle - initialAngle),
                            std::cos(estimatedAngle - initialAngle)
                        );

                        std::cout << "ICP estimated angle: "
                                  << estimatedAngle
                                  << " | Odom initial angle: "
                                  << initialAngle
                                  << " | Difference: "
                                  << estimatedAngle - initialAngle
                                  << std::endl;

                        bool validICP =
                            translationDifference < 0.25 &&
                            std::abs(angleDifference) < 0.15;

                        if (validICP) {
                            std::cout << "ICP ACCEPTED | Translation: "
                                      << translation.transpose()
                                      << " | Rotation: "
                                      << estimatedAngle << " rad\n";

                            // Invert the ICP transformation to recover robot motion
                            Eigen::Matrix2d robotRelativeRotation = rotation.transpose();

                            Eigen::Vector2d robotRelativeTranslation =
                                -rotation.transpose() * translation;

                            // Convert relative translation into global coordinates
                            Eigen::Matrix2d globalRotation;
                            globalRotation <<
                                std::cos(icpTheta), -std::sin(icpTheta),
                                std::sin(icpTheta),  std::cos(icpTheta);

                            Eigen::Vector2d globalTranslation =
                                globalRotation * robotRelativeTranslation;

                            // Update global ICP pose
                            icpX += globalTranslation(0);
                            icpY += globalTranslation(1);

                            icpTheta += std::atan2(
                                robotRelativeRotation(1, 0),
                                robotRelativeRotation(0, 0)
                            );

                            icpTheta = std::atan2(
                                std::sin(icpTheta),
                                std::cos(icpTheta)
                            );
                        }
                        else {
                            std::cout << "ICP REJECTED | Translation difference: "
                                      << translationDifference
                                      << " m | Angle difference: "
                                      << angleDifference << " rad\n";
                        }
                    }
                }

                previousOdomX = odometry.x;
                previousOdomY = odometry.y;
                previousOdomTheta = odometry.theta;

                previousPointCloud = currentPointCloud;
                hasPreviousScan = true;

                if (scenario == 0 && sim == 0) {
                    map.integrateScan(
                        ekfState(0),
                        ekfState(1),
                        ekfState(2),
                        scan,
                        8.0
                    );

                    odometryMap.integrateScan(
                        odometry.x,
                        odometry.y,
                        odometry.theta,
                        scan,
                        8.0
                    );
                }

                if (scenario == 0 && sim == 0) {
                for (int j = 0; j < scan.size(); j++) {

                        double angle = 2.0 * M_PI * j / scan.size();

                        lidarFile << time << ","
                                  << robot.x << ","
                                  << robot.y << ","
                                  << robot.theta << ","
                                  << angle << ","
                                  << scan[j] << "\n";
                    }
                }

                // Odometry position error
                double odometryError = std::sqrt(
                    std::pow(robot.x - odometry.x, 2) +
                    std::pow(robot.y - odometry.y, 2)
                );

                double ekfError = std::sqrt(
                    std::pow(robot.x - ekfState(0), 2) +
                    std::pow(robot.y - ekfState(1), 2)
                );

                errorsOverTime[sim][i] = odometryError;

                ekfErrorsOverTime[sim][i] = ekfError;

                double icpError = std::sqrt(
                    std::pow(robot.x - icpX, 2) +
                    std::pow(robot.y - icpY, 2)
                );

                double icpAngleError = std::atan2(
                    std::sin(robot.theta - icpTheta),
                    std::cos(robot.theta - icpTheta)
                );

                double currentTime = (i + 1) * dt;

                // Save robot state
                if (sim == 0) {
                    Eigen::Vector3d ekfState = ekf.getState();
                
                    file << currentTime << ","
                         << robot.x << ","
                         << robot.y << ","
                         << robot.theta << ","
                         << odometry.x << ","
                         << odometry.y << ","
                         << odometry.theta << ","
                         << ekfState(0) << ","
                         << ekfState(1) << ","
                         << ekfState(2) << ","
                         << icpX << ","
                         << icpY << ","
                         << icpTheta << ","
                         << odometryError << ","
                         << ekfError << ","
                         << icpError << ","
                         << icpAngleError << "\n";
                }
            }

            lidarFile.close();

            double finalError = std::sqrt(
                std::pow(robot.x - odometry.x, 2) +
                std::pow(robot.y - odometry.y, 2)
            );

            finalErrors.push_back(finalError);

            Eigen::Vector3d finalEfkState = ekf.getState();

            double finalEfkError = sqrt(
                (robot.x - finalEfkState(0)) * (robot.x - finalEfkState(0)) +
                (robot.y - finalEfkState(1)) * (robot.y - finalEfkState(1))
            );
            
            finalEfkErrors.push_back(finalEfkError);

            double finalIcpError = std::sqrt(
                std::pow(robot.x - icpX, 2) +
                std::pow(robot.y - icpY, 2)
            );

            std::cout << "\nICP final localization error: "
                      << finalIcpError << " m\n";
        }

        std::vector<double> meanErrorOverTime(simulationSteps, 0.0);
        std::vector<double> stdErrorOverTime(simulationSteps, 0.0);

        std::vector<double> meanEfkErrorOverTime(simulationSteps, 0.0);
        std::vector<double> stdEfkErrorOverTime(simulationSteps, 0.0);
        
        for (int i = 0; i < simulationSteps; i++) {
        
            // Calculate mean error
            for (int sim = 0; sim < numSimulations; sim++) {
                meanErrorOverTime[i] += errorsOverTime[sim][i];
            }
        
            meanErrorOverTime[i] /= numSimulations;
        
            // Calculate variance
            double variance = 0.0;
        
            for (int sim = 0; sim < numSimulations; sim++) {
                variance += std::pow(
                    errorsOverTime[sim][i] - meanErrorOverTime[i], 2
                );
            }
        
            variance /= numSimulations;
        
            stdErrorOverTime[i] = std::sqrt(variance);


            // Calculate EKF mean error
            for (int sim = 0; sim < numSimulations; sim++) {
                meanEfkErrorOverTime[i] += ekfErrorsOverTime[sim][i];
            }

            meanEfkErrorOverTime[i] /= numSimulations;

            // Calculate EKF variance
            double ekfVariance = 0.0;

            for (int sim = 0; sim < numSimulations; sim++) {
                ekfVariance += std::pow(
                    ekfErrorsOverTime[sim][i] - meanEfkErrorOverTime[i], 2
                );
            }

            ekfVariance /= numSimulations;

            stdEfkErrorOverTime[i] = std::sqrt(ekfVariance);
        }
        

        // Calculate statistics
        double meanError = std::accumulate(
            finalErrors.begin(), finalErrors.end(), 0.0
        ) / numSimulations;

        double maxError = *std::max_element(
            finalErrors.begin(), finalErrors.end()
        );

        double variance = 0.0;

        for (double error : finalErrors) {
            variance += std::pow(error - meanError, 2);
        }

        variance /= numSimulations;

        double standardDeviation = std::sqrt(variance);

        std::cout << "\n===== ODOMETRY STATISTICS =====\n";
        std::cout << "Number of simulations: " << numSimulations << "\n";
        std::cout << "Mean final error: " << meanError << " m\n";
        std::cout << "Maximum final error: " << maxError << " m\n";
        std::cout << "Standard deviation: " << standardDeviation << " m\n";

        // EKF final error statistics
        double meanEfkError = std::accumulate(
            finalEfkErrors.begin(),
            finalEfkErrors.end(),
            0.0
        ) / finalEfkErrors.size();

        double varianceEfkError = 0.0;

        for (double error : finalEfkErrors) {
            varianceEfkError +=
                (error - meanEfkError) * (error - meanEfkError);
        }

        varianceEfkError /= finalEfkErrors.size();

        double stdEfkError = std::sqrt(varianceEfkError);

        std::cout << "\nEKF final error statistics:\n";
        std::cout << "Mean error: " << meanEfkError << " m\n";
        std::cout << "Standard deviation: " << stdEfkError << " m\n";

        file.close();

        std::cout << "\nTrajectory saved to trajectory_"<< scenario << ".csv\n";

        // Save error statistics to CSV
        std::string errorFilename = "error_statistics_" + std::to_string(scenario) + ".csv";

        std::ofstream errorFile(errorFilename);

        if (!errorFile.is_open()) {
            std::cerr << "Error: cannot create error_statistics.csv\n";
            return 1;
        }

        errorFile << "time,odom_mean,odom_std,odom_lower,odom_upper,"
                     "ekf_mean,ekf_std,ekf_lower,ekf_upper\n";
        errorFile << std::fixed << std::setprecision(6);

        for (int i = 0; i < simulationSteps; i++) {

            double time = (i + 1) * dt;

            double lowerBound = meanErrorOverTime[i] - stdErrorOverTime[i];
            double upperBound = meanErrorOverTime[i] + stdErrorOverTime[i];

            double ekfLowerBound = meanEfkErrorOverTime[i] - stdEfkErrorOverTime[i];
            double ekfUpperBound = meanEfkErrorOverTime[i] + stdEfkErrorOverTime[i];

            errorFile << time << ","
                      << meanErrorOverTime[i] << ","
                      << stdErrorOverTime[i] << ","
                      << lowerBound << ","
                      << upperBound << ","
                      << meanEfkErrorOverTime[i] << ","
                      << stdEfkErrorOverTime[i] << ","
                      << ekfLowerBound << ","
                      << ekfUpperBound << "\n";
        }

        errorFile.close();

    }

    map.saveToCSV("occupancy_grid_ekf.csv");
    odometryMap.saveToCSV("occupancy_grid_odometry.csv");

    return 0;
}
