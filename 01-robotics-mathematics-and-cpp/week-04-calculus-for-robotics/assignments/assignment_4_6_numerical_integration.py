"""Assignment 4.6 — Numerical Integration, Acceleration-to-Velocity, and Odometry."""

import os
from pathlib import Path

import matplotlib
if not (os.environ.get("DISPLAY") or os.environ.get("WAYLAND_DISPLAY")):
    matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np


def left_riemann(values: np.ndarray, dt: float) -> float:
    """Task A: Integrate samples using left rectangle approximation."""
    return float(np.sum(values[:-1]) * dt)


def trapezoidal_integration(values: np.ndarray, dt: float) -> float:
    """Task B: Integrate samples using trapezoidal approximation."""
    return float(np.sum((values[:-1] + values[1:]) / 2.0) * dt)


def cumulative_trapezoidal(values: np.ndarray, dt: float, initial_value: float = 0.0) -> np.ndarray:
    """Return cumulative integral at every sample using trapezoidal rule."""
    out = [float(initial_value)]
    for i in range(len(values) - 1):
        out.append(out[-1] + float((values[i] + values[i + 1]) / 2.0) * dt)
    return np.array(out)


def integrate_acceleration(
    acceleration: np.ndarray,
    dt: float,
    initial_velocity: float = 0.0,
) -> np.ndarray:
    """Task C: Estimate velocity at each sample from acceleration samples."""
    velocity = [float(initial_velocity)]
    for i in range(len(acceleration) - 1):
        velocity.append(velocity[-1] + float(acceleration[i]) * dt)
    return np.array(velocity)


def differential_drive_odometry_step(
    x: float,
    y: float,
    theta: float,
    v: float,
    omega: float,
    dt: float,
) -> tuple[float, float, float]:
    """Single Euler step of differential-drive odometry."""
    x_next = x + v * np.cos(theta) * dt
    y_next = y + v * np.sin(theta) * dt
    theta_next = theta + omega * dt
    return float(x_next), float(y_next), float(theta_next)


def main() -> None:
    # Task A & B: Left Riemann vs. Trapezoidal integration
    vel_samples = np.array([2.0, 3.0, 4.0, 5.0, 6.0])
    dt = 0.1

    disp_left = left_riemann(vel_samples, dt)
    disp_trap = trapezoidal_integration(vel_samples, dt)

    print("=== Task A & B — Displacement Integration ===")
    print("Velocity samples (m/s):", vel_samples)
    print(f"Left Riemann displacement : {disp_left:.4f} m")
    print(f"Trapezoidal displacement  : {disp_trap:.4f} m")
    print(f"Difference (Trap - Left)  : {disp_trap - disp_left:.4f} m")
    print(
        "Explanation: Velocity increases linearly from 2 to 6 m/s. Left Riemann uses\n"
        "only the smaller left endpoint on each interval and underestimates the area,\n"
        "whereas trapezoidal averages both endpoints and is exact for linear ramps."
    )

    # Task C: Acceleration to velocity (and cumulative position for plotting)
    acc_samples = np.array([2.0, 2.0, 2.0, 2.0, 2.0])
    vel_est = integrate_acceleration(acc_samples, dt, initial_velocity=0.0)
    pos_est = cumulative_trapezoidal(vel_est, dt, initial_value=0.0)
    t_samples = np.arange(len(acc_samples)) * dt

    print("\n=== Task C — Acceleration to Velocity ===")
    print("Acceleration (m/s^2):", acc_samples)
    print("Estimated velocity (m/s):", vel_est)
    print("Estimated position (m)  :", np.round(pos_est, 4))

    # Task D: Differential-drive odometry (20 iterations, v=1 m/s, omega=0.5 rad/s, dt=0.1 s)
    pose = (0.0, 0.0, 0.0)
    traj = [pose]
    for _ in range(20):
        pose = differential_drive_odometry_step(*pose, v=1.0, omega=0.5, dt=0.1)
        traj.append(pose)
    traj_arr = np.array(traj)

    print("\n=== Task D — Differential-Drive Odometry (20 steps, dt=0.1 s) ===")
    print(
        f"Final pose: x = {pose[0]:.4f} m, y = {pose[1]:.4f} m, "
        f"theta = {pose[2]:.4f} rad ({np.rad2deg(pose[2]):.2f}°)"
    )

    # Task E: Visualisation
    fig, axes = plt.subplots(1, 3, figsize=(15, 4.5))

    axes[0].plot(t_samples, vel_est, marker="o", linewidth=2)
    axes[0].set_title("Estimated Velocity vs. Time")
    axes[0].set_xlabel("Time (s)")
    axes[0].set_ylabel("Velocity (m/s)")
    axes[0].grid(True, linestyle="--", alpha=0.5)

    axes[1].plot(t_samples, pos_est, marker="o", color="tab:orange", linewidth=2)
    axes[1].set_title("Estimated Position vs. Time")
    axes[1].set_xlabel("Time (s)")
    axes[1].set_ylabel("Position (m)")
    axes[1].grid(True, linestyle="--", alpha=0.5)

    axes[2].plot(traj_arr[:, 0], traj_arr[:, 1], marker=".", color="tab:green", linewidth=2, label="Path")
    axes[2].scatter(traj_arr[0, 0], traj_arr[0, 1], color="blue", zorder=5, label="Start")
    axes[2].scatter(traj_arr[-1, 0], traj_arr[-1, 1], color="red", marker="X", zorder=5, label="End")
    axes[2].set_title("Robot Trajectory (20 steps)")
    axes[2].set_xlabel("X position (m)")
    axes[2].set_ylabel("Y position (m)")
    axes[2].set_aspect("equal", adjustable="box")
    axes[2].grid(True, linestyle="--", alpha=0.5)
    axes[2].legend()

    plt.tight_layout()
    out_path = Path(__file__).with_name("integration_plots.png")
    fig.savefig(out_path, dpi=150, bbox_inches="tight")
    print(f"\n=== Task E — Visualisation ===\nSaved plots to: {out_path}")

    if matplotlib.get_backend().lower() != "agg":
        plt.show()
    plt.close(fig)


if __name__ == "__main__":
    main()
