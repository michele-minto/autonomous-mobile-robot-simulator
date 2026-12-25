
import pandas as pd
import matplotlib.pyplot as plt

data = pd.read_csv("trajectory_0.csv")

time = data["time"]

# Position errors
plt.figure(figsize=(11, 5))

plt.plot(time, data["odom_error"], label="Odometry")
plt.plot(time, data["ekf_error"], label="EKF")
plt.plot(time, data["icp_error"], label="ICP")

plt.xlabel("Time [s]")
plt.ylabel("Position error [m]")
plt.title("Localization Error Over Time")
plt.legend()
plt.grid(True)
plt.tight_layout()
plt.show()

# Angular error
plt.figure(figsize=(11, 5))

plt.plot(
    time,
    data["icp_angle_error"] * 180 / 3.141592653589793,
    label="ICP angular error"
)

plt.xlabel("Time [s]")
plt.ylabel("Angular error [degrees]")
plt.title("ICP Angular Localization Error")
plt.legend()
plt.grid(True)
plt.tight_layout()
plt.show()
