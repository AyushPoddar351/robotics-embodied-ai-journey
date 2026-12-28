"""Assignment 3.5 — Differential-Drive Kinematics."""

import numpy as np


def forward_kinematics(v_left: float, v_right: float, track_width: float) -> tuple[float, float]:
    """Convert wheel linear velocities (m/s) into body (v, omega)."""
    v = (v_right + v_left) / 2.0
    omega = (v_right - v_left) / track_width
    return float(v), float(omega)


def inverse_kinematics(v: float, omega: float, track_width: float) -> tuple[float, float]:
    """Convert desired body velocities (v, omega) into wheel speeds (v_left, v_right)."""
    v_left = v - (track_width * omega) / 2.0
    v_right = v + (track_width * omega) / 2.0
    return float(v_left), float(v_right)


def world_velocity(v: float, omega: float, theta: float) -> tuple[float, float, float]:
    """Convert body velocity (v, omega) to world-frame (x_dot, y_dot, omega); theta in rad."""
    x_dot = v * np.cos(theta)
    y_dot = v * np.sin(theta)
    return float(x_dot), float(y_dot), float(omega)


def forward_kinematics_from_wheel_rates(
    omega_left: float,
    omega_right: float,
    wheel_radius: float,
    track_width: float,
) -> tuple[float, float]:
    """Convert wheel angular velocities (rad/s) and wheel radius (m) into body (v, omega)."""
    v_left = wheel_radius * omega_left
    v_right = wheel_radius * omega_right
    return forward_kinematics(v_left, v_right, track_width)


def describe_motion(v_left: float, v_right: float) -> str:
    """Return a concise physical description of differential-drive motion."""
    if np.isclose(v_left, v_right):
        return "Straight forward" if v_left > 0 else ("Straight backward" if v_left < 0 else "Stationary")
    if np.isclose(v_left, -v_right):
        return "Rotate in place CCW" if v_right > v_left else "Rotate in place CW"
    if np.isclose(v_left, 0.0):
        return "Pivot CCW around stationary left wheel"
    if np.isclose(v_right, 0.0):
        return "Pivot CW around stationary right wheel"
    return "Arcing left (CCW)" if v_right > v_left else "Arcing right (CW)"


def main() -> None:
    # Task A: Forward kinematics
    fk_cases = [
        (1.0, 1.0, 0.4),
        (0.5, 1.0, 0.4),
        (-1.0, 1.0, 0.4),
        (0.0, 1.0, 0.4),
        (1.0, 0.0, 0.4),
    ]
    print("=== Task A — Forward Kinematics ===")
    print(f"{'v_L':>6} | {'v_R':>6} | {'L':>5} | {'v (m/s)':>8} | {'ω (rad/s)':>9} | Motion")
    print("-" * 74)
    for vl, vr, width in fk_cases:
        v, omega = forward_kinematics(vl, vr, width)
        print(f"{vl:>6.2f} | {vr:>6.2f} | {width:>5.2f} | {v:>8.2f} | {omega:>9.2f} | {describe_motion(vl, vr)}")

    # Task B & C: Inverse kinematics and round-trip validation
    ik_cases = [
        (1.0, 0.0, 0.4),
        (1.0, 0.5, 0.4),
        (1.0, -0.5, 0.4),
        (0.0, 1.0, 0.4),
        (-1.0, 0.0, 0.4),
    ]
    print("\n=== Task B & C — Inverse Kinematics & Round-Trip Validation ===")
    print(f"{'v':>6} | {'ω':>6} | {'L':>5} | {'v_L':>7} | {'v_R':>7} | {'Recovered (v, ω)':>18} | {'Match':>5}")
    print("-" * 74)
    for v_des, w_des, width in ik_cases:
        vl, vr = inverse_kinematics(v_des, w_des, width)
        v_rec, w_rec = forward_kinematics(vl, vr, width)
        ok = np.allclose([v_rec, w_rec], [v_des, w_des])
        print(
            f"{v_des:>6.2f} | {w_des:>6.2f} | {width:>5.2f} | "
            f"{vl:>7.2f} | {vr:>7.2f} | ({v_rec:>6.2f}, {w_rec:>6.2f}) | {str(ok):>5}"
        )

    # Task D: World-frame motion across headings
    v_body, w_body = 1.0, 0.5
    print(f"\n=== Task D — World-Frame Motion (body v={v_body} m/s, ω={w_body} rad/s) ===")
    print(f"{'Heading':>8} | {'x_dot (m/s)':>12} | {'y_dot (m/s)':>12} | {'ω (rad/s)':>10}")
    print("-" * 52)
    for deg in [0, 45, 90, 180]:
        xd, yd, w = world_velocity(v_body, w_body, np.deg2rad(deg))
        print(f"{deg:>7}° | {xd:>12.4f} | {yd:>12.4f} | {w:>10.4f}")
    print(
        "Explanation: Body speed v remains 1.0 m/s along the robot's forward axis and ω stays\n"
        "0.5 rad/s, while (x_dot, y_dot) rotates with heading θ—pointing along +X at 0°,\n"
        "diagonally (+X, +Y) at 45°, +Y at 90°, and -X at 180°."
    )

    # Task E: Wheel angular velocities
    r_wheel = 0.05
    track_w = 0.4
    w_left, w_right = 10.0, 20.0
    v_lin, w_ang = forward_kinematics_from_wheel_rates(w_left, w_right, r_wheel, track_w)
    print("\n=== Task E — Wheel Angular Velocities ===")
    print(f"Wheel radius = {r_wheel} m, Track width = {track_w} m")
    print(f"Wheel rates  = ({w_left} rad/s, {w_right} rad/s) -> linear wheel speeds ({r_wheel * w_left:.2f}, {r_wheel * w_right:.2f}) m/s")
    print(f"Robot body velocity: v = {v_lin:.2f} m/s, ω = {w_ang:.2f} rad/s")


if __name__ == "__main__":
    main()
