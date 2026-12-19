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
    Rx = rotation_x(roll)
    Ry = rotation_y(pitch)
    Rz = rotation_z(yaw)
    return Rz @ Ry @ Rx


def clean(arr: np.ndarray) -> np.ndarray:
    """Round floating-point noise and normalize -0.0 to 0.0."""
    return np.round(arr, decimals=6) + 0.0


def main() -> None:
    # 3. Rotation matrix for Roll=30, Pitch=45, Yaw=60
    roll, pitch, yaw = 30.0, 45.0, 60.0
    R = euler_to_rotation_matrix(roll, pitch, yaw)

    print(f"3. R for Roll={roll}°, Pitch={pitch}°, Yaw={yaw}° (Z-Y-X):")
    print(clean(R))

    # 4. Verify R^T @ R == I and det(R) == 1
    ortho_ok = np.allclose(R.T @ R, np.eye(3))
    det_val = np.linalg.det(R)
    det_ok = np.isclose(det_val, 1.0)
    print(f"\n4. R.T @ R == I: {ortho_ok}")
    print(f"   det(R) = {det_val:.6f} (== 1: {det_ok})")

    # 5. Rotate [1, 0, 0] using R
    p = np.array([1.0, 0.0, 0.0])
    p_rot = R @ p
    print("\n5. Rotated point R @ [1, 0, 0]:", clean(p_rot))

    # 6 & 7. Non-commutativity: compare Rz(90) @ Rx(90) @ p vs Rx(90) @ Rz(90) @ p
    res_zx = rotation_z(90) @ rotation_x(90) @ p
    res_xz = rotation_x(90) @ rotation_z(90) @ p
    differ = not np.allclose(res_zx, res_xz)
    print("\n6. Order comparison on p = [1, 0, 0]:")
    print("   Rz(90°) @ Rx(90°) @ p =", clean(res_zx))
    print("   Rx(90°) @ Rz(90°) @ p =", clean(res_xz))
    print("7. Results differ:", differ)

    # 8. Pitch sweep table & gimbal lock singularity near 90 deg
    pitches = [0, 45, 89, 90, 91, 180]
    print("\n8. Pitch sweep (Roll=30°, Yaw=60°) vs (Roll=0°, Yaw=30°):")
    print(f"{'Pitch':>7} | {'cos(pitch)':>10} | {'R(30,p,60) @ [1,0,0]':>24} | {'Same as R(0,p,30)?':>18}")
    print("-" * 68)
    for pit in pitches:
        R_a = euler_to_rotation_matrix(30, pit, 60)
        R_b = euler_to_rotation_matrix(0, pit, 30)
        col_x = clean(R_a @ p)
        same_mat = np.allclose(R_a, R_b)
        cos_p = np.cos(np.radians(pit))
        print(f"{pit:>6}° | {cos_p:>10.6f} | {str(col_x):>24} | {str(same_mat):>18}")

    print(
        "\nSingularity note (Gimbal Lock near pitch = 90°):\n"
        "  At pitch = 90°, cos(pitch) drops to 0 and the Y-rotation aligns the local X\n"
        "  (roll) axis with the global Z (yaw) axis. One rotational degree of freedom\n"
        "  collapses: infinitely many (roll, yaw) pairs with the same (roll - yaw)\n"
        "  produce the exact same rotation matrix (e.g., (30°, 90°, 60°) == (0°, 90°, 30°)).\n"
        "  Near 90° (such as 89° and 91°), small changes in 3D orientation cause large,\n"
        "  ill-conditioned swings in recovered roll and yaw angles."
    )


if __name__ == "__main__":
    main()
