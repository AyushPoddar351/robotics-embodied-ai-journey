import numpy as np


def rotation_matrix_2d(angle_rad):
    """Return a 2D rotation matrix."""
    c = np.cos(angle_rad)
    s = np.sin(angle_rad)

    return np.array([
        [c, -s],
        [s,  c]
    ])


def homogeneous_transform(theta_rad, x, y):
    """Create a 2D homogeneous transformation matrix."""
    c = np.cos(theta_rad)
    s = np.sin(theta_rad)

    return np.array([
        [c, -s, x],
        [s,  c, y],
        [0,  0, 1]
    ])


def forward_kinematics_2link(l1, l2, theta1_deg, theta2_deg):
    """Calculate end-effector pose using transformation matrices."""

    # Convert degrees to radians
    theta1 = np.radians(theta1_deg)
    theta2 = np.radians(theta2_deg)

    # First link transformation (rotate by theta1, then translate l1 along rotated link)
    x1 = l1 * np.cos(theta1)
    y1 = l1 * np.sin(theta1)

    T01 = homogeneous_transform(theta1, x1, y1)

    # Second link transformation relative to link 1 (rotate by theta2, then translate l2)
    x2 = l2 * np.cos(theta2)
    y2 = l2 * np.sin(theta2)

    T12 = homogeneous_transform(theta2, x2, y2)

    # Combine transformations
    T02 = T01 @ T12

    # Extract end-effector position
    position = T02[:2, 2]

    # Extract absolute end-effector orientation
    orientation = np.degrees(theta1 + theta2)

    return T02, position, orientation


def main():
    L1 = 2.0
    L2 = 1.5

    theta1 = 30
    theta2 = 45

    T02, position, orientation = forward_kinematics_2link(
        L1, L2, theta1, theta2
    )

    print("Final transformation T02:")
    print(T02)

    print("\nEnd-effector position:")
    print(f"X: {position[0]:.4f}")
    print(f"Y: {position[1]:.4f}")

    print(f"\nOrientation: {orientation:.2f} degrees")


if __name__ == "__main__":
    main()
