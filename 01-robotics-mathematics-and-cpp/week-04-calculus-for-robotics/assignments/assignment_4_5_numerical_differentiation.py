"""Assignment 4.5 — Numerical Differentiation Methods, Robot Velocity/Acceleration, and Noise."""

import numpy as np


def forward_difference(f, x: float, h: float) -> float:
    return float((f(x + h) - f(x)) / h)


def backward_difference(f, x: float, h: float) -> float:
    return float((f(x) - f(x - h)) / h)


def central_difference(f, x: float, h: float) -> float:
    return float((f(x + h) - f(x - h)) / (2.0 * h))


def f_poly(x: float) -> float:
    return x**3 + 2.0 * x**2 - 5.0 * x + 3.0


def df_poly_analytical(x: float) -> float:
    return 3.0 * x**2 + 4.0 * x - 5.0


def finite_diff_series(t: np.ndarray, y: np.ndarray) -> np.ndarray:
    """Compute dy/dt using central differences on interior points and one-sided at endpoints."""
    dy = np.empty_like(y, dtype=float)
    dy[0] = (y[1] - y[0]) / (t[1] - t[0])
    dy[-1] = (y[-1] - y[-2]) / (t[-1] - t[-2])
    for i in range(1, len(y) - 1):
        dy[i] = (y[i + 1] - y[i - 1]) / (t[i + 1] - t[i - 1])
    return dy


def run_task_a_and_b() -> None:
    """Tasks A & B: Compare forward, backward, and central differences across step sizes."""
    x = 2.0
    exact = df_poly_analytical(x)

    print("=== Task A — Compare Three Methods at x = 2 (h = 0.1) ===")
    h0 = 0.1
    fwd0 = forward_difference(f_poly, x, h0)
    bwd0 = backward_difference(f_poly, x, h0)
    ctr0 = central_difference(f_poly, x, h0)
    print(f"Analytical f'(2): {exact:.6f}")
    print(f"Forward  (h=0.1): {fwd0:.6f} (err = {abs(fwd0 - exact):.6e})")
    print(f"Backward (h=0.1): {bwd0:.6f} (err = {abs(bwd0 - exact):.6e})")
    print(f"Central  (h=0.1): {ctr0:.6f} (err = {abs(ctr0 - exact):.6e})")

    print("\n=== Task B — Step-Size Experiment (h = 0.1, 0.01, 0.001, 0.0001) ===")
    print(f"{'h':>8} | {'Forward Err':>13} | {'Backward Err':>13} | {'Central Err':>13}")
    print("-" * 57)
    for h in [0.1, 0.01, 0.001, 0.0001]:
        e_fwd = abs(forward_difference(f_poly, x, h) - exact)
        e_bwd = abs(backward_difference(f_poly, x, h) - exact)
        e_ctr = abs(central_difference(f_poly, x, h) - exact)
        print(f"{h:>8.4f} | {e_fwd:>13.6e} | {e_bwd:>13.6e} | {e_ctr:>13.6e}")


def run_task_c_d_e() -> None:
    """Tasks C, D, & E: Discrete velocity, acceleration, and measurement-noise experiment."""
    time = np.array([0.0, 0.1, 0.2, 0.3, 0.4])
    position = np.array([0.00, 0.12, 0.28, 0.48, 0.72])
    dt = time[1] - time[0]

    vel_forward = np.diff(position) / dt              # valid at indices 0..3
    vel_backward = np.diff(position) / dt             # valid at indices 1..4
    vel_central = finite_diff_series(time, position)  # forward at 0, central 1..3, backward at 4

    print("\n=== Task C — Robot Velocity from Discrete Measurements ===")
    print("Time (s)        :", time)
    print("Position (m)    :", position)
    print("Forward (t=0..0.3) :", np.round(vel_forward, 4))
    print("Backward (t=0.1..0.4):", np.round(vel_backward, 4))
    print("Central w/ ends    :", np.round(vel_central, 4))

    # Task D: Acceleration from central velocity estimates
    acc = finite_diff_series(time, vel_central)
    print("\n=== Task D — Acceleration from Velocity Measurements ===")
    print("Acceleration (m/s^2):", np.round(acc, 4))
    print(
        "Why acceleration is noisier: Numerical differentiation amplifies high-frequency\n"
        "noise by ~1/Δt. Differentiating twice (position -> velocity -> acceleration)\n"
        "amplifies small position noise by ~1/Δt^2 (here 1/0.1^2 = 100x)."
    )

    # Task E: Reproducible noise experiment
    rng = np.random.default_rng(42)
    noise = rng.normal(0.0, 0.01, size=position.shape)
    noisy_position = position + noise
    vel_noisy = finite_diff_series(time, noisy_position)
    acc_noisy = finite_diff_series(time, vel_noisy)

    print("\n=== Task E — Noise Experiment (seed=42, sigma=0.01 m) ===")
    print("Position noise (m)     :", np.round(noise, 5))
    print("Noisy position (m)     :", np.round(noisy_position, 5))
    print("Clean velocity (m/s)   :", np.round(vel_central, 4))
    print("Noisy velocity (m/s)   :", np.round(vel_noisy, 4))
    print("Velocity diff (m/s)    :", np.round(vel_noisy - vel_central, 4))
    print("Noisy acceleration     :", np.round(acc_noisy, 4))


def main() -> None:
    run_task_a_and_b()
    run_task_c_d_e()


if __name__ == "__main__":
    main()
