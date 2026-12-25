import numpy as np
import matplotlib.pyplot as plt

ekf_grid = np.loadtxt("occupancy_grid_ekf.csv", delimiter=",")
odometry_grid = np.loadtxt("occupancy_grid_odometry.csv", delimiter=",")

fig, axes = plt.subplots(1, 2, figsize=(14, 6))

for ax, grid, title in zip(
    axes,
    [odometry_grid, ekf_grid],
    ["Odometry mapping", "EKF mapping"]
):
    image = ax.imshow(
        grid,
        cmap="gray_r",
        origin="lower",
        extent=[0, 10, 0, 10],
        vmin=-1,
        vmax=1
    )

    ax.set_title(title)
    ax.set_xlabel("X [m]")
    ax.set_ylabel("Y [m]")

fig.colorbar(
    image,
    ax=axes.ravel().tolist(),
    label="Occupancy (-1: Unknown, 0: Free, 1: Occupied)"
)

plt.tight_layout()
plt.show()