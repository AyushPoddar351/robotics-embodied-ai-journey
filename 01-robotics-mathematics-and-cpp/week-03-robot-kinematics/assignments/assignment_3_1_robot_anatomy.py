"""Assignment 3.1 — Robot Anatomy, DOF Analysis, and 2-Link Forward Kinematics."""

import numpy as np


def task_a_joint_classification() -> None:
    """Task A: Classify the joint type for each physical mechanism."""
    examples = [
        ("1. Robotic elbow rotating around an axis", "Revolute (R) — 1 rotational DOF"),
        ("2. Linear actuator extending and retracting", "Prismatic (P) — 1 translational DOF"),
        ("3. Robot gripper rotating its wrist", "Revolute (R) — 1 rotational DOF"),
        ("4. Linear rail moving a robot along a track", "Prismatic (P) — 1 translational DOF"),
    ]

    print("=== Task A — Joint Classification ===")
    for description, joint_type in examples:
        print(f"  {description}\n    -> {joint_type}")


def task_b_dof_analysis() -> None:
    """Task B: Identify the number of independent DOFs for each robot."""
    # Each independent revolute or prismatic joint contributes 1 DOF
    robots = [
        ("1. Planar robot with 2 revolute joints (RR)", [1, 1]),
        ("2. Robot with 3 independent revolute joints (RRR)", [1, 1, 1]),
        ("3. Cartesian robot with 3 independent linear axes (PPP)", [1, 1, 1]),
        ("4. Robot with 6 independent revolute joints (6R)", [1, 1, 1, 1, 1, 1]),
    ]

    print("\n=== Task B — DOF Analysis ===")
    for description, joint_dofs in robots:
        total_dof = int(np.sum(joint_dofs))
        print(f"  {description} -> {total_dof} DOF")


def forward_kinematics_2link(
    theta1_deg: float,
    theta2_deg: float,
    l1: float = 1.0,
    l2: float = 1.0,
) -> np.ndarray:
    """Compute (x, y) end-effector position for a 2-link planar RR arm.

    Uses standard planar forward kinematics:
      x = l1 * cos(theta1) + l2 * cos(theta1 + theta2)
      y = l1 * sin(theta1) + l2 * sin(theta1 + theta2)
    """
    t1 = np.radians(theta1_deg)
    t2 = np.radians(theta2_deg)
    x = l1 * np.cos(t1) + l2 * np.cos(t1 + t2)
    y = l1 * np.sin(t1) + l2 * np.sin(t1 + t2)
    return np.array([x, y])


def task_c_forward_kinematics(l1: float = 1.0, l2: float = 1.0) -> None:
    """Task C: Evaluate and compare three 2-link planar arm configurations."""
    # Given base angles (30°, 45°), then vary theta1 -> 45° and theta2 -> 90°
    configs = [
        ("1. Given angles (θ1=30°, θ2=45°)", 30.0, 45.0),
        ("2. θ1 changed to 45° (θ2=45°)", 45.0, 45.0),
        ("3. θ2 changed to 90° (θ1=30°)", 30.0, 90.0),
    ]

    print(f"\n=== Task C — 2-Link Forward Kinematics (L1={l1}, L2={l2}) ===")
    results = []
    for label, th1, th2 in configs:
        pos = forward_kinematics_2link(th1, th2, l1=l1, l2=l2)
        reach = float(np.linalg.norm(pos))
        results.append((label, pos, reach))
        print(f"  {label}")
        print(f"    End-effector (x, y): ({pos[0]:.4f}, {pos[1]:.4f}), reach r = {reach:.4f}")

    # Compare the three configurations relative to the baseline (30°, 45°)
    base_pos = results[0][1]
    print("\n  Comparison vs. baseline (30°, 45°):")
    print(
        f"  - Increasing θ1 (30° -> 45°) rotates the whole arm rigidly around the base:\n"
        f"    Δ(x, y) = ({results[1][1][0] - base_pos[0]:+.4f}, {results[1][1][1] - base_pos[1]:+.4f}), "
        f"while reach r stays constant ({results[1][2]:.4f})."
    )
    print(
        f"  - Increasing θ2 (45° -> 90°) bends the elbow inward:\n"
        f"    Δ(x, y) = ({results[2][1][0] - base_pos[0]:+.4f}, {results[2][1][1] - base_pos[1]:+.4f}), "
        f"reducing reach r from {results[0][2]:.4f} to {results[2][2]:.4f}."
    )


def main() -> None:
    task_a_joint_classification()
    task_b_dof_analysis()
    task_c_forward_kinematics(l1=1.0, l2=1.0)


if __name__ == "__main__":
    main()
