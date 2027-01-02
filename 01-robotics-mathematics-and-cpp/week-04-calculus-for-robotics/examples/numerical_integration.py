import numpy as np


def left_riemann(velocity, dt):
    """Integrate using left rectangle approximation."""
    displacement = 0.0

    for i in range(len(velocity) - 1):
        displacement += velocity[i] * dt

    return displacement


def trapezoidal_integration(velocity, dt):
    """Integrate using trapezoidal approximation."""
    displacement = 0.0

    for i in range(len(velocity) - 1):
        displacement += (
            (velocity[i] + velocity[i + 1]) / 2
        ) * dt

    return displacement


def integrate_acceleration(acceleration, dt, initial_velocity=0):
    """Estimate velocity from acceleration samples."""
    velocity = [initial_velocity]

    for i in range(len(acceleration) - 1):
        next_velocity = velocity[-1] + acceleration[i] * dt
        velocity.append(next_velocity)

    return np.array(velocity)


def differential_drive_odometry(v, omega, dt, initial_pose=(0, 0, 0)):
    """Estimate robot pose using Euler integration."""
    x, y, theta = initial_pose

    x += v * np.cos(theta) * dt
    y += v * np.sin(theta) * dt
    theta += omega * dt

    return x, y, theta


# Example 1: Integrating velocity
velocity = np.array([1, 2, 3, 4])
dt = 0.1

left = left_riemann(velocity, dt)
trapezoidal = trapezoidal_integration(velocity, dt)

print("Left Riemann:", left, "m")
print("Trapezoidal:", trapezoidal, "m")


# Example 2: Integrating acceleration
acceleration = np.array([2, 2, 2, 2, 2])
velocity_estimate = integrate_acceleration(acceleration, 0.1)

print("Estimated velocities:", velocity_estimate)


# Example 3: Robot odometry
pose = (0, 0, 0)

for step in range(10):
    pose = differential_drive_odometry(
        v=1.0,
        omega=0.5,
        dt=0.1,
        initial_pose=pose
    )

print("Final robot pose:", pose)
