
import csv
import matplotlib.pyplot as plt

scenarios = {
    0: "Straight",
    1: "Left turn",
    2: "Mixed"
}

fig, axes = plt.subplots(3, 1, figsize=(11, 14))

for scenario, name in scenarios.items():

    filename = f"error_statistics_{scenario}.csv"

    time = []
    odom_mean = []
    odom_lower = []
    odom_upper = []
    ekf_mean = []
    ekf_lower = []
    ekf_upper = []

    with open(filename, "r") as file:
        reader = csv.DictReader(file)

        for row in reader:
            time.append(float(row["time"]))

            odom_mean.append(float(row["odom_mean"]))
            odom_lower.append(float(row["odom_lower"]))
            odom_upper.append(float(row["odom_upper"]))

            ekf_mean.append(float(row["ekf_mean"]))
            ekf_lower.append(float(row["ekf_lower"]))
            ekf_upper.append(float(row["ekf_upper"]))

    ax = axes[scenario]

    ax.plot(time, odom_mean, label="Odometry", linewidth=2)
    ax.fill_between(time, odom_lower, odom_upper, alpha=0.15)

    ax.plot(time, ekf_mean, label="EKF", linewidth=2)
    ax.fill_between(time, ekf_lower, ekf_upper, alpha=0.15)

    ax.set_title(name)
    ax.set_xlabel("Time [s]")
    ax.set_ylabel("Position error [m]")
    ax.grid(True)
    ax.legend()

plt.suptitle("Odometry vs EKF - Localization Error", fontsize=14)
plt.tight_layout()
plt.show()
