import numpy as np


def rotation_x(angle_deg: float) -> np.ndarray:
    """Return the 3x3 rotation matrix around the X axis for angle_deg."""
    theta = np.radians(angle_deg)
    return np.array([
        [1, 0, 0],
        [0, np.cos(theta), -np.sin(theta)],
        [0, np.sin(theta), np.cos(theta)],
    ])


def rotation_y(angle_deg: float) -> np.ndarray:
    """Return the 3x3 rotation matrix around the Y axis for angle_deg."""
    theta = np.radians(angle_deg)
    return np.array([
        [np.cos(theta), 0, np.sin(theta)],
        [0, 1, 0],
        [-np.sin(theta), 0, np.cos(theta)],
    ])


def rotation_z(angle_deg: float) -> np.ndarray:
    """Return the 3x3 rotation matrix around the Z axis for angle_deg."""
    theta = np.radians(angle_deg)
    return np.array([
        [np.cos(theta), -np.sin(theta), 0],
        [np.sin(theta), np.cos(theta), 0],
        [0, 0, 1],
    ])


def main() -> None:
    """Test 90-degree X, Y, Z rotations and verify SO(3) matrix properties."""
    point = np.array([1.0, 0.0, 0.0])
    rotations = [
        ("X", rotation_x(90)),
        ("Y", rotation_y(90)),
        ("Z", rotation_z(90)),
    ]

    print(f"Input point: {point}\n")

    for axis, R in rotations:
        rotated = R @ point
        det = np.linalg.det(R)
        ortho = R.T @ R

        print(f"=== Rotation around {axis} by 90° ===")
        print("Matrix:")
        print(R)
        print("Rotated point:", rotated)
        print("Rounded point:", np.round(rotated, decimals=6))
        print(f"Determinant: {det:.6f} (approx 1: {np.isclose(det, 1.0)})")
        print("Orthogonality check (R.T @ R):")
        print(np.round(ortho, decimals=6))
        print(f"Is orthogonal (R.T @ R ≈ I): {np.allclose(ortho, np.eye(3))}\n")


if __name__ == "__main__":
    main()
