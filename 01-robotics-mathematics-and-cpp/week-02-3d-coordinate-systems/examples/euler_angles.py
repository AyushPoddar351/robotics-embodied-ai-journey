import numpy as np


def rotation_x(angle_deg):
    theta = np.radians(angle_deg)
    c, s = np.cos(theta), np.sin(theta)

    return np.array([
        [1, 0, 0],
        [0, c, -s],
        [0, s, c]
    ])


def rotation_y(angle_deg):
    theta = np.radians(angle_deg)
    c, s = np.cos(theta), np.sin(theta)

    return np.array([
        [c, 0, s],
        [0, 1, 0],
        [-s, 0, c]
    ])


def rotation_z(angle_deg):
    theta = np.radians(angle_deg)
    c, s = np.cos(theta), np.sin(theta)

    return np.array([
        [c, -s, 0],
        [s, c, 0],
        [0, 0, 1]
    ])


def euler_to_rotation_matrix(roll, pitch, yaw):
    Rx = rotation_x(roll)
    Ry = rotation_y(pitch)
    Rz = rotation_z(yaw)

    # Z-Y-X convention: X acts first
    R = Rz @ Ry @ Rx

    return R


def main():
    roll = 30
    pitch = 45
    yaw = 60

    R = euler_to_rotation_matrix(roll, pitch, yaw)

    print("Euler angles:")
    print(f"Roll: {roll}, Pitch: {pitch}, Yaw: {yaw}")

    print("\nRotation matrix:")
    print(np.round(R, 4))

    print("\nDeterminant:")
    print(np.linalg.det(R))

    print("\nOrthogonality:")
    print(np.allclose(R.T @ R, np.eye(3)))


if __name__ == "__main__":
    main()
