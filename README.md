# Autonomous Mobile Robot Simulator

A small 2D mobile robot simulator written in C++17 that demonstrates the main stages of an autonomous navigation stack:

**perception -> mapping -> localization -> planning -> control**

The project uses a differential-drive robot model, a simulated LiDAR, an occupancy grid and Python scripts for visualizing trajectories and results. It is designed as an educational project rather than a production robotics framework.

## Demonstration

The simulator plans a path around a vertical obstacle and uses Pure Pursuit to reach the target while applying velocity and acceleration constraints.

<p align="center">
  <img src="docs/images/navigation.png" alt="A* path planning and Pure Pursuit navigation" width="720">
</p>

It also compares robot odometry, EKF and ICP estimates against the simulated ground-truth pose.

<p align="center">
  <img src="docs/images/localization.png" alt="Localization error comparison" width="720">
</p>

## Features

- **Robot motion:** differential-drive kinematics, wheel-encoder odometry and noisy measurements.
- **Sensing:** 360-degree 2D LiDAR ray casting and 2D point-cloud conversion.
- **Mapping:** occupancy-grid integration from true, EKF and odometry poses.
- **Localization:** wheel odometry, EKF with simulated GPS updates and 2D ICP scan matching.
- **Planning:** A* on an 8-connected grid with configurable obstacle inflation.
- **Control:** Pure Pursuit with lookahead, curvature-based speed adaptation and linear/angular acceleration limits.

## Representative Results

| Metric | Result |
|---|---:|
| Navigation goal reached | Yes |
| A* path length | 61 cells |
| Final distance to goal | 0.137 m |
| Odometry final position error | 0.252 m |
| EKF final position error | 0.158 m |
| ICP final position error | 0.201 m |

The values above come from one representative run and may change with random noise or configuration parameters.

## Requirements

- C++17 compiler
- CMake 3.16 or newer
- Eigen3
- Python 3, NumPy, pandas and Matplotlib

On Ubuntu/Debian:

```bash
sudo apt update
sudo apt install build-essential cmake libeigen3-dev python3 python3-pip
python3 -m pip install numpy pandas matplotlib
```

## Build and Run

```bash
cmake -S . -B build
cmake --build build
```

Run the complete navigation and localization simulation:

```bash
./build/robot_sim
```

Run the standalone synthetic ICP test:

```bash
./build/test_icp
```

## Visualization

The executable writes CSV files in the directory from which it is run. Generate the simulation data first, then run a plot script from the project root:

```bash
python3 plot_navigation.py
python3 plot_occupancy_grid.py
python3 plot_lidar.py
python3 plot_localization_errors.py
```

## Project Structure

```text
robotics-project/
├── include/          # C++ headers
├── src/              # C++ implementations
├── docs/
│   └── images/       # Result figures
├── plot_*.py         # Python visualization scripts
├── CMakeLists.txt
└── README.md
```

The generated CSV files are ignored by Git and can be recreated by running `robot_sim`.

## Limitations

This is a 2D simulation with simplified sensors and noise. It does not include ROS integration, real-world sensor calibration or physical robot hardware. The EKF uses simulated GPS measurements, while ICP matches consecutive LiDAR point clouds initialized with odometry.
