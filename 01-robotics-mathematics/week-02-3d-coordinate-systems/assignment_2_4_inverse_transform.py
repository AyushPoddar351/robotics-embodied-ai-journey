import numpy as np


def rotation_x(angle_deg: float) -> np.ndarray:
    """Return the 3x3 rotation matrix around the X axis."""
    theta = np.radians(angle_deg)
    c, s = np.cos(theta), np.sin(theta)
    return np.array([
        [1.0, 0.0, 0.0],
        [0.0,   c,  -s],
        [0.0,   s,   c],
    ])


def rotation_y(angle_deg: float) -> np.ndarray:
    """Return the 3x3 rotation matrix around the Y axis."""
    theta = np.radians(angle_deg)
    c, s = np.cos(theta), np.sin(theta)
    return np.array([
        [  c, 0.0,   s],
        [0.0, 1.0, 0.0],
        [ -s, 0.0,   c],
    ])


def rotation_z(angle_deg: float) -> np.ndarray:
    """Return the 3x3 rotation matrix around the Z axis."""
    theta = np.radians(angle_deg)
    c, s = np.cos(theta), np.sin(theta)
    return np.array([
        [  c,  -s, 0.0],
        [  s,   c, 0.0],
        [0.0, 0.0, 1.0],
    ])


def create_transform(R: np.ndarray, t: np.ndarray) -> np.ndarray:
    """Create a 4x4 SE(3) homogeneous transformation matrix from R and t."""
    T = np.eye(4)
    T[:3, :3] = R
    T[:3, 3] = t
    return T


def inverse_transform(T: np.ndarray) -> np.ndarray:
    """Compute the analytical inverse of a 4x4 SE(3) rigid-body transform."""
    R = T[:3, :3]
    t = T[:3, 3]

    T_inv = np.eye(4)
    T_inv[:3, :3] = R.T
    T_inv[:3, 3] = -R.T @ t
    return T_inv


def clean(arr: np.ndarray) -> np.ndarray:
    """Round floating-point noise and normalize -0.0 to 0.0."""
    return np.round(arr, decimals=6) + 0.0


def main() -> None:
    # 4. Transformation: 90 deg around Y, translation [1, 2, 3]
    R = rotation_y(90)
    t = np.array([1.0, 2.0, 3.0])
    T = create_transform(R, t)
    T_inv = inverse_transform(T)

    # 5. Transform point [2, 1, 4] into destination frame
    point = np.array([2.0, 1.0, 4.0])
    point_h = np.append(point, 1.0)
    transformed_h = T @ point_h

    # 6. Apply inverse transformation to recover original point
    recovered_h = T_inv @ transformed_h

    print("4. Transformation T (Ry(90°), t=[1, 2, 3]):")
    print(clean(T))
    print("\n   Inverse transformation T_inv:")
    print(clean(T_inv))

    print("\n5. Original point   :", point)
    print("   Transformed point:", clean(transformed_h[:3]))

    print("\n6. Recovered point  :", clean(recovered_h[:3]))

    # 7. Verify T @ T_inv == I_4 and T_inv @ T == I_4
    print("\n7. T @ T_inv == I_4:", np.allclose(T @ T_inv, np.eye(4)))
    print("   T_inv @ T == I_4:", np.allclose(T_inv @ T, np.eye(4)))

    # 8. Verify recovered point with np.allclose()
    print("8. Recovered point matches original (np.allclose):", np.allclose(recovered_h[:3], point))


if __name__ == "__main__":
    main()
