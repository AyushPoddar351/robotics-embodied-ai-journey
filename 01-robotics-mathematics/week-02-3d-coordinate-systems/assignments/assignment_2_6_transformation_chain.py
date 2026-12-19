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


def euler_to_rotation_matrix(roll: float, pitch: float, yaw: float) -> np.ndarray:
    """Convert Euler angles (deg) to a 3x3 rotation matrix using Z-Y-X convention."""
    return rotation_z(yaw) @ rotation_y(pitch) @ rotation_x(roll)


def create_transform(R: np.ndarray, t: np.ndarray) -> np.ndarray:
    """Create a 4x4 SE(3) homogeneous transformation matrix from R and t."""
    T = np.eye(4)
    T[:3, :3] = R
    T[:3, 3] = t
    return T


def inverse_transform(T: np.ndarray) -> np.ndarray:
    """Compute the analytical inverse of a 4x4 SE(3) transformation matrix."""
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
    # 4. Robot pose in world: t=[4, 3, 0], roll=0, pitch=0, yaw=45
    T_WB = create_transform(
        euler_to_rotation_matrix(roll=0.0, pitch=0.0, yaw=45.0),
        np.array([4.0, 3.0, 0.0]),
    )

    # 5. Camera pose relative to robot: t=[0.3, 0.0, 0.6], roll=0, pitch=15, yaw=0
    T_BC = create_transform(
        euler_to_rotation_matrix(roll=0.0, pitch=15.0, yaw=0.0),
        np.array([0.3, 0.0, 0.6]),
    )

    # Object in camera coordinates
    p_C = np.array([2.0, 0.5, 1.0, 1.0])

    # 6. Camera -> Robot
    p_B = T_BC @ p_C

    # 7. Robot -> World (sequential)
    p_W_sequential = T_WB @ p_B

    # 8. Combined transformation T_WC = T_WB @ T_BC
    T_WC = T_WB @ T_BC

    # 9. Camera -> World (direct)
    p_W_combined = T_WC @ p_C

    # 10. Verify sequential and combined results match
    methods_agree = np.allclose(p_W_sequential, p_W_combined)

    # 11. Compute T_WC^-1 and recover original camera-frame point
    T_WC_inv = inverse_transform(T_WC)
    p_C_recovered = T_WC_inv @ p_W_combined

    # 12. Verify recovered point matches original
    recovery_matches = np.allclose(p_C_recovered, p_C)

    print("4. T_WB (Robot in world):")
    print(clean(T_WB))
    print("\n5. T_BC (Camera in robot):")
    print(clean(T_BC))
    print("\n6. Object in robot frame (p_B):", clean(p_B[:3]))
    print("7. Object in world frame (sequential):", clean(p_W_sequential[:3]))
    print("\n8. T_WC = T_WB @ T_BC:")
    print(clean(T_WC))
    print("\n9. Object in world frame (combined):", clean(p_W_combined[:3]))
    print("10. Sequential and combined agree (np.allclose):", methods_agree)
    print("\n11. Recovered camera point (T_WC^-1 @ p_W):", clean(p_C_recovered[:3]))
    print("12. Recovered matches original (np.allclose):", recovery_matches)


if __name__ == "__main__":
    main()
