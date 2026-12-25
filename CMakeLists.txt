cmake_minimum_required(VERSION 3.16)

project(RoboticsProject)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(Eigen3 3.3 REQUIRED NO_MODULE)

add_executable(robot_sim
    src/main.cpp
    src/Robot.cpp
    src/Environment.cpp
    src/Lidar.cpp
    src/OccupancyGrid.cpp
    src/EKF.cpp
    src/PathPlanner.cpp
    src/PathFollower.cpp
    src/ICP.cpp
)

target_link_libraries(robot_sim PRIVATE Eigen3::Eigen)
target_include_directories(robot_sim PRIVATE include)

add_executable(test_icp
    src/test_icp.cpp
    src/ICP.cpp
)

target_link_libraries(test_icp PRIVATE Eigen3::Eigen)
target_include_directories(test_icp PRIVATE include)
