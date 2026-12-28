"""Assignment 3.4 — Differential Kinematics, Numerical Jacobian Validation, and Singularities."""

import numpy as np


def fk_2link_rad(t1_rad: float, t2_rad: float, L1: float, L2: float) -> np.ndarray:
    """Compute end-effector (x, y) from joint angles in radians."""
    x = L1 * np.cos(t1_rad) + L2 * np.cos(t1_rad + t2_rad)
    y = L1 * np.sin(t1_rad) + L2 * np.sin(t1_rad + t2_rad)
    return np.array([x, y])


def jacobian_2link(theta1_deg: float, theta2_deg: float, L1: float, L2: float) -> np.ndarray:
    """Task A: Return the 2x2 analytical Jacobian matrix for a 2-link planar arm."""
    t1 = np.radians(theta1_deg)
    t2 = np.radians(theta2_deg)
    return np.array([
        [
            -L1 * np.sin(t1) - L2 * np.sin(t1 + t2),
            -L2 * np.sin(t1 + t2),
        ],
        [
            L1 * np.cos(t1) + L2 * np.cos(t1 + t2),
            L2 * np.cos(t1 + t2),
        ],
    ])


def numerical_jacobian_2link(
    theta1_deg: float,
    theta2_deg: float,
    L1: float,
    L2: float,
    eps_rad: float = 1e-5,
) -> np.ndarray:
    """Estimate the 2x2 Jacobian via forward finite-difference perturbations."""
    t1 = np.radians(theta1_deg)
    t2 = np.radians(theta2_deg)
    p0 = fk_2link_rad(t1, t2, L1, L2)

    p_dt1 = fk_2link_rad(t1 + eps_rad, t2, L1, L2)
    p_dt2 = fk_2link_rad(t1, t2 + eps_rad, L1, L2)

    col1 = (p_dt1 - p0) / eps_rad
    col2 = (p_dt2 - p0) / eps_rad
    return np.column_stack((col1, col2))


def main() -> None:
    L1, L2 = 2.0, 1.5
    theta1, theta2 = 30.0, 45.0

    # Task A & B: Analytical Jacobian and end-effector velocity
    J = jacobian_2link(theta1, theta2, L1, L2)
    q_dot = np.array([0.1, 0.2])  # rad/s
    p_dot = J @ q_dot

    print("=== Task A & B — Analytical Jacobian & End-Effector Velocity ===")
    print("J:")
    print(J)
    print(f"Joint velocity (rad/s)      : {q_dot}")
    print(f"End-effector velocity (m/s) : {p_dot}")

    # Task C: Numerical Jacobian validation
    eps = 1e-5
    J_num = numerical_jacobian_2link(theta1, theta2, L1, L2, eps_rad=eps)
    max_err = float(np.max(np.abs(J - J_num)))
    matches = np.allclose(J, J_num, rtol=1e-4, atol=1e-4)

    print(f"\n=== Task C — Numerical Validation (eps = {eps} rad) ===")
    print("Numerical Jacobian:")
    print(J_num)
    print(f"Max absolute error : {max_err:.6e}")
    print(f"np.allclose() match: {matches}")

    # Task D: Singularity analysis across theta2 values
    print(f"\n=== Task D — Singularity Analysis (theta1={theta1}°, L1={L1}, L2={L2}) ===")
    print(f"{'θ2 (°)':>7} | {'det(J)':>10} | {'Singular?':<10} | Explanation")
    print("-" * 74)
    for t2_test in [0.0, 45.0, 90.0, 180.0]:
        J_test = jacobian_2link(theta1, t2_test, L1, L2)
        det_val = float(np.linalg.det(J_test))
        is_singular = np.isclose(det_val, 0.0, atol=1e-6)
        if t2_test == 0.0:
            reason = "Arm fully extended; links collinear (no radial motion)"
        elif t2_test == 180.0:
            reason = "Arm fully folded back; links collinear (no radial motion)"
        elif t2_test == 90.0:
            reason = "Max manipulability (|det(J)| = L1*L2)"
        else:
            reason = "Non-singular; full 2D velocity control"
        print(f"{t2_test:>6.0f}° | {det_val:>10.4f} | {str(is_singular):<10} | {reason}")


if __name__ == "__main__":
    main()
