
import numpy as np


def rotation_z(angle_deg: float) -> np.ndarray:
    theta = np.radians(angle_deg)
    c, s = np.cos(theta), np.sin(theta)

    return np.array([
        [c, -s, 0.0],
        [s,  c, 0.0],
        [0.0, 0.0, 1.0]
    ])


def create_transform(R: np.ndarray, t: np.ndarray) -> np.ndarray:
    T = np.eye(4)
    T[:3, :3] = R
    T[:3, 3] = t
    return T


def inverse_transform(T: np.ndarray) -> np.ndarray:
    """Calculate the inverse of a rigid-body transform."""
    R = T[:3, :3]
    t = T[:3, 3]

    T_inv = np.eye(4)
    T_inv[:3, :3] = R.T
    T_inv[:3, 3] = -R.T @ t

    return T_inv


def main():
    # Camera pose relative to robot
    R = rotation_z(90)
    t = np.array([2.0, 3.0, 1.0])

    T = create_transform(R, t)
    T_inv = inverse_transform(T)

    # Original point in camera coordinates
    point_camera = np.array([1.0, 0.0, 0.0, 1.0])

    # Transform camera -> robot
    point_robot = T @ point_camera

    # Transform robot -> camera
    recovered_camera = T_inv @ point_robot

    print("Camera-to-robot transformation:")
    print(np.round(T, 6))

    print("\nRobot-to-camera inverse transformation:")
    print(np.round(T_inv, 6))

    print("\nOriginal camera point:")
    print(point_camera[:3])

    print("\nRobot-frame point:")
    print(np.round(point_robot[:3], 6))

    print("\nRecovered camera point:")
    print(np.round(recovered_camera[:3], 6))

    # Verify inverse properties
    print("\nT @ T_inv equals identity:")
    print(np.allclose(T @ T_inv, np.eye(4)))

    print("T_inv @ T equals identity:")
    print(np.allclose(T_inv @ T, np.eye(4)))


if __name__ == "__main__":
    main()
