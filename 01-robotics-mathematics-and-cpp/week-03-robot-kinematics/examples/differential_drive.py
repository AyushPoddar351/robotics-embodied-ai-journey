import numpy as np


def forward_kinematics(v_left, v_right, track_width):
    """
    Convert wheel linear velocities into robot body velocities.

    Returns:
        v: forward velocity (m/s)
        omega: angular velocity (rad/s)
    """
    v = (v_right + v_left) / 2.0
    omega = (v_right - v_left) / track_width

    return v, omega


def inverse_kinematics(v, omega, track_width):
    """
    Convert desired robot body velocities into wheel velocities.

    Returns:
        v_left: left wheel linear velocity (m/s)
        v_right: right wheel linear velocity (m/s)
    """
    v_left = v - (track_width * omega) / 2.0
    v_right = v + (track_width * omega) / 2.0

    return v_left, v_right


def world_velocity(v, omega, theta):
    """
    Convert body velocity into world-frame velocity.

    theta is in radians.
    """
    x_dot = v * np.cos(theta)
    y_dot = v * np.sin(theta)

    return x_dot, y_dot, omega


# Robot parameters
track_width = 0.4

# Desired motion
v_desired = 1.0
omega_desired = 0.5

# Inverse kinematics
v_left, v_right = inverse_kinematics(
    v_desired, omega_desired, track_width
)

print("Left wheel:", v_left)
print("Right wheel:", v_right)

# Forward kinematics validation
v, omega = forward_kinematics(
    v_left, v_right, track_width
)

print("Robot velocity:", v)
print("Angular velocity:", omega)

# World-frame velocity at 30 degrees
theta = np.deg2rad(30)

print("World velocity:",
      world_velocity(v, omega, theta))
