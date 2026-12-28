import numpy as np


def differential_drive_fk(v_left, v_right, track_width):
    v = (v_left + v_right) / 2.0
    omega = (v_right - v_left) / track_width
    return v, omega


def integrate_pose(x, y, theta, v, omega, dt):
    """
    Forward Euler integration of differential-drive motion.

    theta is in radians.
    dt is in seconds.
    """
    x_next = x + v * np.cos(theta) * dt
    y_next = y + v * np.sin(theta) * dt
    theta_next = theta + omega * dt

    return x_next, y_next, theta_next


def simulate_robot(v_left, v_right, track_width, duration, dt):
    # Initial pose
    x, y, theta = 0.0, 0.0, 0.0

    v, omega = differential_drive_fk(
        v_left, v_right, track_width
    )

    trajectory = [(0.0, x, y, theta)]

    steps = int(round(duration / dt))

    for step in range(steps):
        x, y, theta = integrate_pose(
            x, y, theta, v, omega, dt
        )

        time = (step + 1) * dt
        trajectory.append((time, x, y, theta))

    return np.array(trajectory)


# Robot parameters
track_width = 0.4
v_left = 0.9
v_right = 1.1

# Simulate for 5 seconds
dt = 0.01
duration = 5.0

trajectory = simulate_robot(
    v_left, v_right, track_width, duration, dt
)

print("Final pose:", trajectory[-1])

# Position after every 1 second
for row in trajectory[::100]:
    print(
        f"t={row[0]:.1f}s, "
        f"x={row[1]:.3f}, "
        f"y={row[2]:.3f}, "
        f"theta={np.rad2deg(row[3]):.2f} deg"
    )
