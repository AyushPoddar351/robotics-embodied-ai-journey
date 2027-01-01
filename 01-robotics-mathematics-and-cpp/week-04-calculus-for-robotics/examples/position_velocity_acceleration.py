import numpy as np
import matplotlib.pyplot as plt

# Time values
t = np.linspace(0, 4, 100)

# Position function
position = 2 * t**2 + 3 * t + 1

# Analytical velocity
velocity = 4 * t + 3

# Analytical acceleration
acceleration = np.full_like(t, 4.0)

# Display values at t = 2
time = 2

x = 2 * time**2 + 3 * time + 1
v = 4 * time + 3
a = 4

print(f"Position: {x:.2f} m")
print(f"Velocity: {v:.2f} m/s")
print(f"Acceleration: {a:.2f} m/s^2")

# Plot all three quantities
fig, axes = plt.subplots(3, 1, figsize=(9, 9))

axes[0].plot(t, position)
axes[0].set_title("Position vs Time")
axes[0].set_ylabel("Position (m)")
axes[0].grid(True)

axes[1].plot(t, velocity)
axes[1].set_title("Velocity vs Time")
axes[1].set_ylabel("Velocity (m/s)")
axes[1].grid(True)

axes[2].plot(t, acceleration)
axes[2].set_title("Acceleration vs Time")
axes[2].set_xlabel("Time (s)")
axes[2].set_ylabel("Acceleration (m/s²)")
axes[2].grid(True)

plt.tight_layout()
plt.show()
