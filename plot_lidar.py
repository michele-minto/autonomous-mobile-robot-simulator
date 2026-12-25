import csv
import numpy as np
import matplotlib.pyplot as plt

angles = []
distances = []

with open("lidar_scan.csv", "r") as file:
    reader = csv.DictReader(file)

    for row in reader:
        angles.append(float(row["angle"]))
        distances.append(float(row["distance"]))

# Convert polar coordinates to Cartesian coordinates
x = np.array(distances) * np.cos(angles)
y = np.array(distances) * np.sin(angles)

plt.figure(figsize=(8, 8))

valid = np.array(distances) < 8.0

plt.scatter(x[valid], y[valid], s=10, label="Detected obstacles")

from matplotlib.patches import Rectangle

obstacles = [
    (2.0, 3.0, 1.0, 0.5),
    (5.0, 2.0, 1.5, 1.0),
    (4.0, 6.0, 0.5, 2.0)
]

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

# Robot position
plt.scatter(0, 0, color="red", s=100, label="Robot")

plt.xlabel("X [m]")
plt.ylabel("Y [m]")
plt.title("LiDAR Map - Cartesian Coordinates")

plt.axis("equal")
plt.xlim(-8, 8)
plt.ylim(-8, 8)

plt.grid(True)
plt.legend()
plt.tight_layout()
plt.show()