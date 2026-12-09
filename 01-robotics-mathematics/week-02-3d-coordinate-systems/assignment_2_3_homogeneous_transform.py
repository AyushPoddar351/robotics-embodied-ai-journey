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


def clean(arr: np.ndarray) -> np.ndarray:
    """Round floating-point noise and normalize -0.0 to 0.0."""
    return np.round(arr, decimals=6) + 0.0


def main() -> None:
    point_h = np.array([1.0, 0.0, 0.0, 1.0])

    # 3. First transformation: 90 deg around Z, translation [2, 3, 1]
    T1 = create_transform(rotation_z(90), np.array([2.0, 3.0, 1.0]))

    # 4. Transform point [1, 0, 0] using T1
    point_after_t1 = T1 @ point_h

    # 5. Second transformation: 90 deg around X, translation [0, 1, 0]
    T2 = create_transform(rotation_x(90), np.array([0.0, 1.0, 0.0]))

    # 6. Compose transformations (T_combined = T1 @ T2) and apply to point
    T_combined = T1 @ T2
    point_combined = T_combined @ point_h

    # 7. Verify the last row of each transformation matrix is [0, 0, 0, 1]
    expected_last_row = np.array([0.0, 0.0, 0.0, 1.0])

    print("3. T1 (Rz(90°), t=[2, 3, 1]):")
    print(clean(T1))
    print("\n4. Point [1, 0, 0] transformed by T1:", clean(point_after_t1[:3]))

    print("\n5. T2 (Rx(90°), t=[0, 1, 0]):")
    print(clean(T2))
    print("\n6. T_combined = T1 @ T2:")
    print(clean(T_combined))
    print("   Point [1, 0, 0] transformed by T_combined:", clean(point_combined[:3]))
    print("   Matches T1 @ (T2 @ point):", np.allclose(point_combined, T1 @ (T2 @ point_h)))

    print("\n7. Last row == [0, 0, 0, 1] verification:")
    for name, mat in [("T1", T1), ("T2", T2), ("T_combined", T_combined)]:
        ok = np.allclose(mat[3, :], expected_last_row)
        print(f"   {name}: {mat[3, :]} -> {ok}")


if __name__ == "__main__":
    main()
