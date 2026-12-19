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


def clean(arr: np.ndarray) -> np.ndarray:
    """Round small floating-point noise and normalize -0.0 to 0.0."""
    return np.round(arr, decimals=6) + 0.0


def main() -> None:
    # 2. Rotate [1, 0, 0] by 90 deg around each axis
    p1 = np.array([1.0, 0.0, 0.0])
    print("2. Rotating [1, 0, 0] by 90° around each axis:")
    print("  X (90°):", clean(rotation_x(90) @ p1))
    print("  Y (90°):", clean(rotation_y(90) @ p1))
    print("  Z (90°):", clean(rotation_z(90) @ p1))

    # 3. Rotate [0, 1, 0] by 180 deg around Z
    p2 = np.array([0.0, 1.0, 0.0])
    p2_rot = rotation_z(180) @ p2
    print("\n3. Rotating [0, 1, 0] by 180° around Z:")
    print("  Result:", clean(p2_rot))

    # 4. Combine rotations: R = R_z(90°) @ R_y(45°) @ R_x(30°)
    R = rotation_z(90) @ rotation_y(45) @ rotation_x(30)
    print("\n4. Combined rotation R = R_z(90°) @ R_y(45°) @ R_x(30°):")
    print(clean(R))

    # 5. Verify determinant is 1
    det = np.linalg.det(R)
    print(f"\n5. Determinant: {det:.6f} (isclose to 1: {np.isclose(det, 1.0)})")

    # 6. Verify orthogonality: R^T @ R == I using np.allclose()
    ortho_ok = np.allclose(R.T @ R, np.eye(3))
    print(f"6. R.T @ R == I (np.allclose): {ortho_ok}")


if __name__ == "__main__":
    main()
