"""Assignment 3.6 — Motion Integration, Trajectory Plotting, and Odometry."""

import os
from pathlib import Path

import matplotlib
if not (os.environ.get("DISPLAY") or os.environ.get("WAYLAND_DISPLAY")):
    matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np


def differential_drive_fk(v_left: float, v_right: float, track_width: float) -> tuple[float, float]:
    """Convert wheel linear velocities (m/s) into body (v, omega)."""
    v = (v_left + v_right) / 2.0
    omega = (v_right - v_left) / track_width
    return float(v), float(omega)


def integrate_pose(
    x: float,
    y: float,
    theta: float,
    v: float,
    omega: float,
    dt: float,
) -> tuple[float, float, float]:
    """Task A: Forward Euler integration of differential-drive motion (theta in rad)."""
    x_next = x + v * np.cos(theta) * dt
    y_next = y + v * np.sin(theta) * dt
    theta_next = theta + omega * dt
    return float(x_next), float(y_next), float(theta_next)


def simulate_robot(
    v_left: float,
    v_right: float,
    track_width: float,
    duration: float,
    dt: float,
) -> np.ndarray:
    """Task B: Simulate differential-drive motion and return trajectory [t, x, y, theta]."""
    x, y, theta = 0.0, 0.0, 0.0
    v, omega = differential_drive_fk(v_left, v_right, track_width)

    trajectory = [(0.0, x, y, theta)]
    steps = int(round(duration / dt))

    for step in range(steps):
        x, y, theta = integrate_pose(x, y, theta, v, omega, dt)
        trajectory.append(((step + 1) * dt, x, y, theta))

    return np.array(trajectory)


def odometry_update(
    x: float,
    y: float,
    theta: float,
    delta_s_left: float,
    delta_s_right: float,
    track_width: float,
) -> tuple[float, float, float]:
    """Task D: Update robot pose from wheel encoder displacement increments."""
    delta_s = (delta_s_right + delta_s_left) / 2.0
    delta_theta = (delta_s_right - delta_s_left) / track_width

    x_next = x + delta_s * np.cos(theta)
    y_next = y + delta_s * np.sin(theta)
    theta_next = theta + delta_theta
    return float(x_next), float(y_next), float(theta_next)


def run_task_a() -> None:
    """Test single-step Euler pose integration on four canonical motions."""
    dt = 0.1
    cases = [
        ("Straight motion", 1.0, 0.0),
        ("Forward + left turn", 1.0, 0.5),
        ("Forward + right turn", 1.0, -0.5),
        ("Rotation in place", 0.0, 1.0),
    ]
    print("=== Task A — Single-Step Euler Pose Integration (from 0, 0, 0; dt=0.1s) ===")
    for label, v, omega in cases:
        xn, yn, thn = integrate_pose(0.0, 0.0, 0.0, v, omega, dt)
        print(f"  {label:<22}: x={xn:.4f} m, y={yn:.4f} m, theta={np.rad2deg(thn):.2f}°")


def run_task_b_and_c(track_width: float = 0.4, duration: float = 5.0) -> None:
    """Simulate 3 wheel regimes at dt=0.1 and dt=0.01, compare, and plot."""
    regimes = [
        ("Straight (1.0, 1.0)", 1.0, 1.0),
        ("Left curve (0.5, 1.0)", 0.5, 1.0),
        ("Right curve (1.0, 0.5)", 1.0, 0.5),
    ]

    print(f"\n=== Task B — 5s Trajectory Simulation Comparison (dt=0.1 vs dt=0.01) ===")
    trajectories_fine: list[tuple[str, np.ndarray]] = []

    for label, vl, vr in regimes:
        traj_coarse = simulate_robot(vl, vr, track_width, duration, dt=0.1)
        traj_fine = simulate_robot(vl, vr, track_width, duration, dt=0.01)
        trajectories_fine.append((label, traj_fine))

        end_c = traj_coarse[-1]
        end_f = traj_fine[-1]
        pos_diff = float(np.hypot(end_c[1] - end_f[1], end_c[2] - end_f[2]))
        print(f"\n  {label}:")
        print(f"    dt=0.10 -> x={end_c[1]:.4f}, y={end_c[2]:.4f}, theta={np.rad2deg(end_c[3]):.2f}°")
        print(f"    dt=0.01 -> x={end_f[1]:.4f}, y={end_f[2]:.4f}, theta={np.rad2deg(end_f[3]):.2f}°")
        print(f"    Final position difference |Δp| = {pos_diff:.4f} m")

    # Task C: Plot X vs Y trajectories with equal axis scaling
    fig, ax = plt.subplots(figsize=(7, 6))
    for label, traj in trajectories_fine:
        ax.plot(traj[:, 1], traj[:, 2], label=label, linewidth=2)
        ax.scatter(traj[0, 1], traj[0, 2], color="green", zorder=5, s=60)
        ax.scatter(traj[-1, 1], traj[-1, 2], marker="X", zorder=5, s=80)

    # Legend proxy entries for start & end markers
    ax.scatter([], [], color="green", label="Start (0, 0)")
    ax.scatter([], [], color="black", marker="X", label="End (t=5s)")

    ax.set_title("Differential-Drive Trajectories (5 s, dt = 0.01 s)")
    ax.set_xlabel("X position (m)")
    ax.set_ylabel("Y position (m)")
    ax.set_aspect("equal", adjustable="box")
    ax.grid(True, linestyle="--", alpha=0.5)
    ax.legend()

    out_path = Path(__file__).with_name("trajectories.png")
    fig.savefig(out_path, dpi=150, bbox_inches="tight")
    print(f"\n=== Task C — Trajectory Plot ===\n  Saved plot to: {out_path}")
    print(
        "  Why equal scaling matters: Equal axis scaling (1:1 aspect ratio) ensures\n"
        "  circular arcs look circular rather than elliptical and turning angles match\n"
        "  their true physical geometry."
    )
    if matplotlib.get_backend().lower() != "agg":
        plt.show()
    plt.close(fig)


def simulate_square_odometry(
    track_width: float,
    right_scale_error: float = 1.0,
    noise_std: float = 0.0,
    seed: int = 42,
) -> tuple[float, float, float]:
    """Simulate a 2m x 2m square path using odometry_update."""
    rng = np.random.default_rng(seed)
    x, y, theta = 0.0, 0.0, 0.0

    # Break each 2 m straight side into 20 steps (0.1 m) and each 90° turn into 10 steps
    straight_steps = 20
    ds_straight = 2.0 / straight_steps
    turn_steps = 10
    ds_turn_right = (track_width * (np.pi / 2.0)) / (2.0 * turn_steps)
    ds_turn_left = -ds_turn_right

    for _ in range(4):
        for _ in range(straight_steps):
            dl = ds_straight + (rng.normal(0.0, noise_std) if noise_std > 0 else 0.0)
            dr = ds_straight * right_scale_error + (rng.normal(0.0, noise_std) if noise_std > 0 else 0.0)
            x, y, theta = odometry_update(x, y, theta, dl, dr, track_width)

        for _ in range(turn_steps):
            dl = ds_turn_left + (rng.normal(0.0, noise_std) if noise_std > 0 else 0.0)
            dr = ds_turn_right * right_scale_error + (rng.normal(0.0, noise_std) if noise_std > 0 else 0.0)
            x, y, theta = odometry_update(x, y, theta, dl, dr, track_width)

    return x, y, theta


def run_task_d_and_e(track_width: float = 0.4) -> None:
    """Test odometry update on an ideal vs. noisy 2 m square path."""
    x_ideal, y_ideal, th_ideal = simulate_square_odometry(track_width, right_scale_error=1.0, noise_std=0.0)
    x_bias, y_bias, th_bias = simulate_square_odometry(track_width, right_scale_error=1.02, noise_std=0.001)

    err_ideal = float(np.hypot(x_ideal, y_ideal))
    err_bias = float(np.hypot(x_bias, y_bias))

    print("\n=== Task D & E — Square-Path Odometry Experiment (2 m sides, 4 x 90° turns) ===")
    print(
        f"  Ideal encoders       : x={x_ideal:+.6f} m, y={y_ideal:+.6f} m, "
        f"theta={np.rad2deg(th_ideal):.2f}° (|err|={err_ideal:.6e} m)"
    )
    print(
        f"  +2% right bias/noise : x={x_bias:+.4f} m, y={y_bias:+.4f} m, "
        f"theta={np.rad2deg(th_bias):.2f}° (|err|={err_bias:.4f} m)"
    )
    print(
        "  Why real odometry drifts: Odometry is dead-reckoning—every small wheel slip,\n"
        "  unequal wheel diameter, track-width mismatch, or encoder noise accumulates\n"
        "  across steps. Orientation errors (Δθ) are especially costly because they skew\n"
        "  all subsequent forward displacements."
    )


def main() -> None:
    run_task_a()
    run_task_b_and_c(track_width=0.4, duration=5.0)
    run_task_d_and_e(track_width=0.4)


if __name__ == "__main__":
    main()
