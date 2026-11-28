import numpy as np


def homogeneous_transform_2d(x: float, y: float, theta_deg: float) -> np.ndarray:
    """Build the 3x3 SE(2) homogeneous transformation matrix for a 2D pose."""
    theta = np.radians(theta_deg)
    c, s = np.cos(theta), np.sin(theta)
    return np.array([
        [c, -s, x],
        [s,  c, y],
        [0.0, 0.0, 1.0],
    ])


def main() -> None:
    """Compute the object's world coordinates across four robot orientations."""
    x, y = 2.0, 3.0
    object_robot = np.array([1.0, 0.0, 1.0])
    orientations_deg = [0, 90, 180, 270]

    print(f"Robot position: ({x}, {y})")
    print(f"Object in robot frame: ({object_robot[0]}, {object_robot[1]})\n")

    for theta_deg in orientations_deg:
        t_world_robot = homogeneous_transform_2d(x, y, theta_deg)
        object_world = t_world_robot @ object_robot
        pos_2d = np.round(object_world[:2], decimals=6)
        print(f"Orientation {theta_deg:>3}° -> World position: ({pos_2d[0]:.1f}, {pos_2d[1]:.1f})")


if __name__ == "__main__":
    main()
