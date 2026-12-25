"""Assignment 3.2 — Transformation-Based Forward Kinematics."""

import numpy as np


def homogeneous_transform(theta_rad: float, x: float, y: float) -> np.ndarray:
    """Create a 3x3 2D homogeneous transformation matrix in SE(2)."""
    c = np.cos(theta_rad)
    s = np.sin(theta_rad)
    return np.array([
        [c, -s, x],
        [s,  c, y],
        [0.0, 0.0, 1.0],
    ])


def fk_transform(l1: float, l2: float, theta1_deg: float, theta2_deg: float) -> tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray, float]:
    """Compute T01, T12, T02, end-effector (x, y), and orientation (deg) from T02."""
    t1 = np.radians(theta1_deg)
    t2 = np.radians(theta2_deg)

    T01 = homogeneous_transform(t1, l1 * np.cos(t1), l1 * np.sin(t1))
    T12 = homogeneous_transform(t2, l2 * np.cos(t2), l2 * np.sin(t2))
    T02 = T01 @ T12

    position = T02[:2, 2]
    # Extract orientation directly from the 2x2 rotation block of T02
    orientation_deg = float(np.degrees(np.arctan2(T02[1, 0], T02[0, 0])))
    return T01, T12, T02, position, orientation_deg


def fk_trigonometric(l1: float, l2: float, theta1_deg: float, theta2_deg: float) -> np.ndarray:
    """Compute end-effector (x, y) using direct trigonometric equations."""
    t1 = np.radians(theta1_deg)
    t2 = np.radians(theta2_deg)
    x = l1 * np.cos(t1) + l2 * np.cos(t1 + t2)
    y = l1 * np.sin(t1) + l2 * np.sin(t1 + t2)
    return np.array([x, y])


def main() -> None:
    l1, l2 = 2.0, 1.5
    theta1, theta2 = 30.0, 45.0

    # Task A: Transformation matrices
    T01, T12, T02, pos_mat, orient_deg = fk_transform(l1, l2, theta1, theta2)
    print("=== Task A — Transformation Matrices (L1=2.0, L2=1.5, θ1=30°, θ2=45°) ===")
    print("T01:\n", np.round(T01, 4) + 0.0)
    print("T12:\n", np.round(T12, 4) + 0.0)
    print("T02 = T01 @ T12:\n", np.round(T02, 4) + 0.0)

    # Task B: Extract end-effector pose and verify expected numerical example
    expected_pos = np.array([2.12027938, 2.44888874])
    expected_orient = 75.0
    pose_matches = (
        np.allclose(pos_mat, expected_pos, atol=1e-4)
        and np.isclose(orient_deg, expected_orient, atol=1e-4)
    )
    print("\n=== Task B — Extract End-Effector Pose ===")
    print(f"X: {pos_mat[0]:.4f}, Y: {pos_mat[1]:.4f}")
    print(f"Orientation (from T02 rotation block): {orient_deg:.2f}°")
    print(f"Matches expected numerical example (2.1203, 2.4489, 75.00°): {pose_matches}")

    # Task C: Validate against direct trigonometric equations
    pos_trig = fk_trigonometric(l1, l2, theta1, theta2)
    methods_match = np.allclose(pos_mat, pos_trig)
    print("\n=== Task C — Validation Against Direct Trigonometry ===")
    print(f"Matrix FK      : ({pos_mat[0]:.6f}, {pos_mat[1]:.6f})")
    print(f"Trigonometric  : ({pos_trig[0]:.6f}, {pos_trig[1]:.6f})")
    print(f"np.allclose()  : {methods_match}")

    # Task D: Experiment across 5 configurations
    experiments = [
        ("A", 0.0, 0.0),
        ("B", 45.0, 45.0),
        ("C", 90.0, 0.0),
        ("D", 30.0, 90.0),
        ("E", -30.0, 60.0),
    ]
    print(f"\n=== Task D — Configuration Experiments (L1={l1}, L2={l2}) ===")
    print(f"{'Config':<7} | {'θ1':>6} | {'θ2':>6} | {'X':>8} | {'Y':>8} | {'Orient (°)':>10} | {'Trig Match':>10}")
    print("-" * 71)
    for label, th1, th2 in experiments:
        _, _, _, pos_m, orient = fk_transform(l1, l2, th1, th2)
        pos_t = fk_trigonometric(l1, l2, th1, th2)
        ok = np.allclose(pos_m, pos_t)
        print(
            f"{label:<7} | {th1:>5.0f}° | {th2:>5.0f}° | "
            f"{pos_m[0]:>8.4f} | {pos_m[1]:>8.4f} | {orient:>10.2f} | {str(ok):>10}"
        )


if __name__ == "__main__":
    main()
