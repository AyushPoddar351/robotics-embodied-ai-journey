"""Assignment 4.2 — Robot Motion Analysis: Position, Velocity, and Acceleration."""

import os
from pathlib import Path

import matplotlib
if not (os.environ.get("DISPLAY") or os.environ.get("WAYLAND_DISPLAY")):
    matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np


def run_task_a() -> None:
    """Task A: Analytical differentiation of x(t) = 3t^2 + 4t + 2 at t = 3 s."""
    t = 3.0
    x = 3.0 * t**2 + 4.0 * t + 2.0
    v = 6.0 * t + 4.0
    a = 6.0

    print("=== Task A — Analytical Differentiation ===")
    print("Position     : x(t) = 3t^2 + 4t + 2")
    print("Velocity     : v(t) = dx/dt = 6t + 4")
    print("Acceleration : a(t) = dv/dt = 6")
    print(f"At t = {t:.0f} s -> x = {x:.2f} m, v = {v:.2f} m/s, a = {a:.2f} m/s^2")


def run_task_b() -> None:
    """Task B: Constant-acceleration kinematics at t = 2, 4, 6 s."""
    x0 = 5.0
    v0 = 2.0
    a = 1.5

    print("\n=== Task B — Constant Acceleration (x0=5 m, v0=2 m/s, a=1.5 m/s^2) ===")
    print(f"{'t (s)':>6} | {'x(t) (m)':>10} | {'v(t) (m/s)':>12}")
    print("-" * 35)
    for t in [2.0, 4.0, 6.0]:
        x = x0 + v0 * t + 0.5 * a * t**2
        v = v0 + a * t
        print(f"{t:>6.1f} | {x:>10.2f} | {v:>12.2f}")


def run_task_c() -> None:
    """Task C: Direction analysis of x(t) = t^2 - 6t + 5."""
    # v(t) = 2t - 6 = 0 -> t_stop = 3 s
    t_stop = 6.0 / 2.0
    x_stop = t_stop**2 - 6.0 * t_stop + 5.0

    t_before, t_after = 1.0, 5.0
    v_before = 2.0 * t_before - 6.0
    v_after = 2.0 * t_after - 6.0

    print("\n=== Task C — Motion Direction (x(t) = t^2 - 6t + 5) ===")
    print("Velocity     : v(t) = 2t - 6")
    print("Acceleration : a(t) = 2 m/s^2")
    print(f"Momentary stop: v(t) = 0 at t = {t_stop:.1f} s (x = {x_stop:.1f} m)")
    print(f"Before (t={t_before:.0f} s): v = {v_before:+.1f} m/s -> moving in NEGATIVE direction")
    print(f"After  (t={t_after:.0f} s): v = {v_after:+.1f} m/s -> moving in POSITIVE direction")


def run_task_d() -> None:
    """Task D: 2D motion vectors for x(t) = 2t^2 + t, y(t) = 3t^2 - 2t."""
    t = 2.0
    pos = np.array([2.0 * t**2 + t, 3.0 * t**2 - 2.0 * t])
    vel = np.array([4.0 * t + 1.0, 6.0 * t - 2.0])
    acc = np.array([4.0, 6.0])

    print("\n=== Task D — 2D Motion Vectors ===")
    print("Velocity vector     : v(t) = [4t + 1, 6t - 2] m/s")
    print("Acceleration vector : a(t) = [4, 6] m/s^2")
    print(f"At t = {t:.0f} s:")
    print(f"  Position     : {pos} m")
    print(f"  Velocity     : {vel} m/s (speed = {np.linalg.norm(vel):.4f} m/s)")
    print(f"  Acceleration : {acc} m/s^2 (|a| = {np.linalg.norm(acc):.4f} m/s^2)")


def run_task_e() -> None:
    """Task E: Plot position, velocity, and acceleration for Task A with units."""
    t = np.linspace(0.0, 5.0, 200)
    x = 3.0 * t**2 + 4.0 * t + 2.0
    v = 6.0 * t + 4.0
    a = np.full_like(t, 6.0)

    fig, axes = plt.subplots(3, 1, figsize=(8, 9), sharex=True)

    axes[0].plot(t, x, linewidth=2)
    axes[0].set_title("Position vs. Time: x(t) = 3t² + 4t + 2")
    axes[0].set_ylabel("Position (m)")
    axes[0].grid(True, linestyle="--", alpha=0.5)

    axes[1].plot(t, v, color="tab:orange", linewidth=2)
    axes[1].set_title("Velocity vs. Time: v(t) = 6t + 4")
    axes[1].set_ylabel("Velocity (m/s)")
    axes[1].grid(True, linestyle="--", alpha=0.5)

    axes[2].plot(t, a, color="tab:green", linewidth=2)
    axes[2].set_title("Acceleration vs. Time: a(t) = 6")
    axes[2].set_xlabel("Time (s)")
    axes[2].set_ylabel("Acceleration (m/s²)")
    axes[2].grid(True, linestyle="--", alpha=0.5)

    plt.tight_layout()
    out_path = Path(__file__).with_name("task_a_motion_plots.png")
    fig.savefig(out_path, dpi=150, bbox_inches="tight")
    print(f"\n=== Task E — Visualization ===\nSaved plots to: {out_path}")

    if matplotlib.get_backend().lower() != "agg":
        plt.show()
    plt.close(fig)


def main() -> None:
    run_task_a()
    run_task_b()
    run_task_c()
    run_task_d()
    run_task_e()


if __name__ == "__main__":
    main()
