import numpy as np
import matplotlib.pyplot as plt

grid = np.zeros((100, 100))
grid[50, 20:80] = 1
grid[50, 65:75] = 0

path = np.loadtxt(
    "astar_path.csv",
    delimiter=",",
    skiprows=1,
    ndmin=2
)

plt.figure(figsize=(8, 8))

plt.imshow(
    grid.T,
    origin="lower",
    extent=[0, 10, 0, 10],
    cmap="gray_r",
    vmin=0,
    vmax=1
)

plt.plot(
    (path[:, 0] + 0.5) * 0.1,
    (path[:, 1] + 0.5) * 0.1,
    "r-", linewidth=2, label="A* path"
)

plt.scatter(2, 5, marker="o", s=100, label="Start")
plt.scatter(8, 5, marker="*", s=150, label="Goal")

plt.xlabel("X [m]")
plt.ylabel("Y [m]")
plt.title("A* Path Planning")
plt.legend()
plt.grid(False)
plt.axis("equal")
plt.show()