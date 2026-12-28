"""Assignment 3.3 — Analytical 2-Link Inverse Kinematics."""

import numpy as np


def forward_kinematics_2link(
    theta1_deg: float,
    theta2_deg: float,
    L1: float,
    L2: float,
) -> np.ndarray:
    """Compute end-effector (x, y) from joint angles in degrees."""
    t1 = np.radians(theta1_deg)
    t2 = np.radians(theta2_deg)
    x = L1 * np.cos(t1) + L2 * np.cos(t1 + t2)
    y = L1 * np.sin(t1) + L2 * np.sin(t1 + t2)
    return np.array([x, y])


def inverse_kinematics_2link(
    x: float,
    y: float,
    L1: float,
    L2: float,
    elbow: str = "down",
) -> tuple[float, float] | None:
    """Compute analytical 2-link IK angles (deg) for elbow 'down' or 'up', or None."""
    if elbow not in ("down", "up"):
        raise ValueError("elbow must be 'down' or 'up'")

    r = float(np.hypot(x, y))

    # Check workspace reachability: |L1 - L2| <= r <= L1 + L2
    if r > L1 + L2 or r < abs(L1 - L2):
        return None

    D = (x**2 + y**2 - L1**2 - L2**2) / (2.0 * L1 * L2)
    D = float(np.clip(D, -1.0, 1.0))

    # Elbow-down uses +arccos(D); elbow-up uses -arccos(D)
    theta2 = np.arccos(D) if elbow == "down" else -np.arccos(D)

    beta = np.arctan2(L2 * np.sin(theta2), L1 + L2 * np.cos(theta2))
    alpha = np.arctan2(y, x)
    theta1 = alpha - beta

    return float(np.degrees(theta1)), float(np.degrees(theta2))


def task_b_fk_ik_loop(L1: float, L2: float) -> None:
    """Task B: Verify FK -> IK loop recovers original joint angles."""
    orig_t1, orig_t2 = 30.0, 45.0
    pos = forward_kinematics_2link(orig_t1, orig_t2, L1, L2)
    recovered = inverse_kinematics_2link(pos[0], pos[1], L1, L2)

    print("=== Task B — FK -> IK Loop Verification ===")
    print(f"Original angles : θ1={orig_t1:.2f}°, θ2={orig_t2:.2f}°")
    print(f"FK position     : ({pos[0]:.4f}, {pos[1]:.4f})")
    if recovered is None:
        print("IK result       : Unreachable")
    else:
        rec_t1, rec_t2 = recovered
        matches = np.allclose([rec_t1, rec_t2], [orig_t1, orig_t2])
        print(f"Recovered angles: θ1={rec_t1:.4f}°, θ2={rec_t2:.4f}°")
        print(f"Matches original (np.allclose): {matches}")


def task_c_multiple_targets(L1: float, L2: float) -> None:
    """Task C: Test reachability, IK angles, and FK verification across 5 targets."""
    targets = [
        ("A", 2.0, 1.0),
        ("B", 1.0, 2.0),
        ("C", 3.0, 0.0),
        ("D", 4.0, 0.0),
        ("E", 0.0, 0.0),
    ]

    print(f"\n=== Task C — Multiple Targets (L1={L1}, L2={L2}, reach=[{abs(L1 - L2):.1f}, {L1 + L2:.1f}]) ===")
    print(f"{'Target':<6} | {'(x, y)':<12} | {'Status':<11} | {'θ1 (°)':>9} | {'θ2 (°)':>9} | {'FK Match':>8}")
    print("-" * 70)

    for label, x, y in targets:
        sol = inverse_kinematics_2link(x, y, L1, L2)
        if sol is None:
            print(f"{label:<6} | ({x:>4.1f}, {y:>4.1f}) | {'Unreachable':<11} | {'—':>9} | {'—':>9} | {'—':>8}")
        else:
            t1, t2 = sol
            fk_pos = forward_kinematics_2link(t1, t2, L1, L2)
            fk_ok = np.allclose(fk_pos, [x, y])
            print(f"{label:<6} | ({x:>4.1f}, {y:>4.1f}) | {'Reachable':<11} | {t1:>9.4f} | {t2:>9.4f} | {str(fk_ok):>8}")


def task_d_elbow_comparison(L1: float, L2: float) -> None:
    """Task D: Compare elbow-down vs. elbow-up solutions for the same target."""
    sample_targets = [
        ("Baseline FK target", 2.1203, 2.4489),
        ("Target A", 2.0, 1.0),
    ]

    print("\n=== Task D — Elbow-Down vs. Elbow-Up Comparison ===")
    for name, x, y in sample_targets:
        down = inverse_kinematics_2link(x, y, L1, L2, elbow="down")
        up = inverse_kinematics_2link(x, y, L1, L2, elbow="up")
        print(f"\n{name} ({x}, {y}):")
        if down is None or up is None:
            print("  Target unreachable")
            continue

        fk_down = forward_kinematics_2link(down[0], down[1], L1, L2)
        fk_up = forward_kinematics_2link(up[0], up[1], L1, L2)
        print(f"  Elbow-down: θ1={down[0]:8.4f}°, θ2={down[1]:8.4f}° -> FK=({fk_down[0]:.4f}, {fk_down[1]:.4f})")
        print(f"  Elbow-up  : θ1={up[0]:8.4f}°, θ2={up[1]:8.4f}° -> FK=({fk_up[0]:.4f}, {fk_up[1]:.4f})")
        print(f"  Both hit target (np.allclose): {np.allclose(fk_down, [x, y]) and np.allclose(fk_up, [x, y])}")


def main() -> None:
    L1, L2 = 2.0, 1.5
    task_b_fk_ik_loop(L1, L2)
    task_c_multiple_targets(L1, L2)
    task_d_elbow_comparison(L1, L2)


if __name__ == "__main__":
    main()
