import csv
import numpy as np
import matplotlib.pyplot as plt

robot_x = []
robot_y = []
robot_theta = []
angles = []
distances = []

with open("lidar_scan.csv", "r") as file:
    reader = csv.DictReader(file)

    for row in reader:
        robot_x.append(float(row["robot_x"]))
        robot_y.append(float(row["robot_y"]))
        robot_theta.append(float(row["robot_theta"]))
        angles.append(float(row["angle"]))
        distances.append(float(row["distance"]))

robot_x = np.array(robot_x)
robot_y = np.array(robot_y)
robot_theta = np.array(robot_theta)
angles = np.array(angles)
distances = np.array(distances)

# Transform LiDAR measurements into global coordinates
global_x = robot_x + distances * np.cos(robot_theta + angles)
global_y = robot_y + distances * np.sin(robot_theta + angles)

# Remove measurements without detected obstacles
valid = distances < 8.0

plt.figure(figsize=(9, 9))

plt.scatter(
    global_x[valid],
    global_y[valid],
    s=2,
    label="Mapped obstacles"
)

# Robot trajectory
plt.plot(
    robot_x,
    robot_y,
    color="red",
    label="Robot trajectory"
)

# Real obstacle positions
obstacles = [
    (2.0, 3.0, 1.0, 0.5),
    (5.0, 2.0, 1.5, 1.0),
    (4.0, 6.0, 0.5, 2.0)
]

from matplotlib.patches import Rectangle

for ox, oy, width, height in obstacles:
    rectangle = Rectangle(
        (ox, oy),
        width,
        height,
        fill=False,
        edgecolor="black",
        linewidth=2
    )
    plt.gca().add_patch(rectangle)

plt.scatter(0, 0, color="red", s=60)

plt.xlabel("X [m]")
plt.ylabel("Y [m]")
plt.title("LiDAR Mapping - Global Coordinates")

plt.axis("equal")
plt.grid(True)
plt.legend()
plt.tight_layout()
plt.show()