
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
    """Combine rotation and translation into a 4x4 transform."""
    T = np.eye(4)
    T[:3, :3] = R
    T[:3, 3] = t
    return T


def main():
    # Camera pose relative to robot
    translation = np.array([2.0, 3.0, 1.0])
    rotation = rotation_z(90)

    # Create homogeneous transformation
    T = create_transform(rotation, translation)

    # Point in camera coordinates
    point_camera = np.array([1.0, 0.0, 0.0, 1.0])

    # Transform point into robot coordinates
    point_robot = T @ point_camera

    print("Transformation matrix:")
    print(np.round(T, 6))

    print("\nPoint in camera frame:")
    print(point_camera[:3])

    print("\nPoint in robot frame:")
    print(np.round(point_robot[:3], 6))


if __name__ == "__main__":
    main()
