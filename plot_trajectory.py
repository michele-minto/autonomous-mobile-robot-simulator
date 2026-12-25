
import matplotlib.pyplot as plt
import csv
import math

time = []
x = []
y = []
odom_x = []
odom_y = []
errors = []

with open("trajectory_0.csv", "r") as file:
    reader = csv.DictReader(file)

    for row in reader:
        time.append(float(row["time"]))
        x.append(float(row["x"]))
        y.append(float(row["y"]))
        odom_x.append(float(row["odom_x"]))
        odom_y.append(float(row["odom_y"]))

# Calculate position error
for i in range(len(x)):
    error = math.sqrt(
        (x[i] - odom_x[i])**2 +
        (y[i] - odom_y[i])**2
    )
    errors.append(error)

# Plot 1: Trajectory comparison
plt.figure(figsize=(9, 7))

plt.plot(x, y, label="Ground Truth", linewidth=2)
plt.plot(odom_x, odom_y, "--", label="Odometry", linewidth=2)

plt.scatter(x[0], y[0], color="green", label="Start")
plt.scatter(x[-1], y[-1], color="red", label="End")

plt.xlabel("X position [m]")
plt.ylabel("Y position [m]")
plt.title("Robot Trajectory: Ground Truth vs Odometry")

plt.axis("equal")
plt.grid(True)
plt.legend()
plt.tight_layout()

# Plot 2: Position error over time
plt.figure(figsize=(9, 5))

plt.plot(time, errors, label="Position error")

plt.xlabel("Time [s]")
plt.ylabel("Position error [m]")
plt.title("Odometry Position Error Over Time")

plt.grid(True)
plt.legend()
plt.tight_layout()

plt.show()

print("Final position error:", errors[-1], "meters")
print("Maximum position error:", max(errors), "meters")
