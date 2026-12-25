
import csv
import numpy as np
import matplotlib.pyplot as plt

# --------------------------------------------------
# 1. Load A* path
# --------------------------------------------------

astar_x = []
astar_y = []

with open("astar_path.csv", "r") as file:
    reader = csv.DictReader(file)

    for row in reader:
        astar_x.append((int(row["x"]) + 0.5) * 0.1)
        astar_y.append((int(row["y"]) + 0.5) * 0.1)

# --------------------------------------------------
# 2. Load robot trajectory
# --------------------------------------------------

time = []
robot_x = []
robot_y = []
velocity = []
angular_velocity = []

with open("navigation_trajectory.csv", "r") as file:
    reader = csv.DictReader(file)

    for row in reader:
        time.append(float(row["time"]))
        robot_x.append(float(row["x"]))
        robot_y.append(float(row["y"]))
        velocity.append(float(row["velocity"]))
        angular_velocity.append(float(row["angular_velocity"]))

time = np.array(time)
robot_x = np.array(robot_x)
robot_y = np.array(robot_y)
velocity = np.array(velocity)
angular_velocity = np.array(angular_velocity)

# --------------------------------------------------
# 3. Calculate accelerations
# --------------------------------------------------

dt = np.diff(time)

acceleration = np.diff(velocity) / dt
acceleration_time = (time[:-1] + time[1:]) / 2.0

angular_acceleration = np.diff(angular_velocity) / dt
angular_acceleration_time = (time[:-1] + time[1:]) / 2.0

# --------------------------------------------------
# 4. Limits
# --------------------------------------------------

velocity_limit = 0.5
linear_acceleration_limit = 0.2
angular_acceleration_limit = 0.5

tolerance = 1e-6

# --------------------------------------------------
# 5. Create plots
# --------------------------------------------------

fig, axes = plt.subplots(4, 1, figsize=(11, 22))

# Plot 1: Trajectory

ax = axes[0]

ax.fill_between(
    [5.0, 5.1], 2.0, 8.0,
    color="gray", alpha=0.5, label="Obstacle"
)

ax.fill_between(
    [5.0, 5.1], 6.5, 7.5,
    color="white", label="Opening"
)

ax.plot(astar_x, astar_y, "b--", label="A* planned path")
ax.plot(robot_x, robot_y, "r-", label="Pure Pursuit trajectory")

ax.scatter(robot_x[0], robot_y[0], marker="o", s=100, label="Start")
ax.scatter(8.05, 5.05, marker="*", s=200, label="Goal")

ax.set_xlabel("X [m]")
ax.set_ylabel("Y [m]")
ax.set_title("A* Path Planning and Pure Pursuit Navigation")
ax.set_xlim(0, 10)
ax.set_ylim(0, 10)
ax.set_aspect("equal")
ax.grid(True)
ax.legend()

# Plot 2: Linear velocity

ax = axes[1]

ax.plot(time, velocity, label="Linear velocity")
ax.axhline(
    velocity_limit,
    linestyle="--",
    label="Maximum velocity"
)

ax.set_xlabel("Time [s]")
ax.set_ylabel("Velocity [m/s]")
ax.set_title("Linear Velocity Profile")
ax.grid(True)
ax.legend()

# Plot 3: Longitudinal acceleration

ax = axes[2]

ax.plot(
    acceleration_time,
    acceleration,
    label="Longitudinal acceleration"
)

ax.axhline(
    linear_acceleration_limit,
    linestyle="--",
    label="Maximum acceleration"
)

ax.axhline(
    -linear_acceleration_limit,
    linestyle="--",
    label="Maximum deceleration"
)

ax.set_xlabel("Time [s]")
ax.set_ylabel("Acceleration [m/s²]")
ax.set_title("Longitudinal Acceleration Profile")
ax.grid(True)
ax.legend()

# Plot 4: Angular acceleration

ax = axes[3]

ax.plot(
    angular_acceleration_time,
    angular_acceleration,
    label="Angular acceleration"
)

ax.axhline(
    angular_acceleration_limit,
    linestyle="--",
    label="Maximum angular acceleration"
)

ax.axhline(
    -angular_acceleration_limit,
    linestyle="--",
    label="Maximum angular deceleration"
)

ax.set_xlabel("Time [s]")
ax.set_ylabel("Acceleration [rad/s²]")
ax.set_title("Angular Acceleration Profile")
ax.grid(True)
ax.legend()

plt.tight_layout()
plt.show()

# --------------------------------------------------
# 6. Performance metrics
# --------------------------------------------------

max_abs_linear_acc = np.max(np.abs(acceleration))
max_abs_angular_acc = np.max(np.abs(angular_acceleration))

print("\n===== NAVIGATION PERFORMANCE =====")

print(f"Maximum velocity: {np.max(velocity):.6f} m/s")
print(f"Minimum velocity: {np.min(velocity):.6f} m/s")

print(f"Maximum longitudinal acceleration: {np.max(acceleration):.10f} m/s²")
print(f"Minimum longitudinal acceleration: {np.min(acceleration):.10f} m/s²")
print(f"Maximum absolute longitudinal acceleration: {max_abs_linear_acc:.10f} m/s²")

print(f"Maximum angular velocity: {np.max(angular_velocity):.6f} rad/s")
print(f"Minimum angular velocity: {np.min(angular_velocity):.6f} rad/s")

print(f"Maximum angular acceleration: {np.max(angular_acceleration):.10f} rad/s²")
print(f"Minimum angular acceleration: {np.min(angular_acceleration):.10f} rad/s²")
print(f"Maximum absolute angular acceleration: {max_abs_angular_acc:.10f} rad/s²")

print(
    f"Angular acceleration excess: "
    f"{max_abs_angular_acc - angular_acceleration_limit:.12f} rad/s²"
)

# --------------------------------------------------
# 7. Constraint validation
# --------------------------------------------------

print("\n===== CONSTRAINT VALIDATION =====")

linear_velocity_ok = np.max(velocity) <= velocity_limit + tolerance

linear_acceleration_ok = (
    max_abs_linear_acc <= linear_acceleration_limit + tolerance
)

angular_acceleration_ok = (
    max_abs_angular_acc <= angular_acceleration_limit + tolerance
)

print(
    "Linear velocity:",
    "PASS" if linear_velocity_ok else "FAIL"
)

print(
    "Longitudinal acceleration:",
    "PASS" if linear_acceleration_ok else "FAIL"
)

print(
    "Angular acceleration:",
    "PASS" if angular_acceleration_ok else "FAIL"
)
