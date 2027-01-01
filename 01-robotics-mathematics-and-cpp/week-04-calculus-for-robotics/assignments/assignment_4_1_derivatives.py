"""Assignment 4.1 — Derivatives from First Principles, Step-Size Study, and Robot Velocity."""


def numerical_derivative(func, x: float, h: float = 0.0001) -> float:
    """Approximate the derivative of func at x using forward finite differences."""
    return (func(x + h) - func(x)) / h


def f_square(x: float) -> float:
    return x**2


def f_quad(x: float) -> float:
    return 3.0 * x**2 + 2.0 * x + 5.0


def g_cubic(x: float) -> float:
    return x**3


def robot_position(t: float) -> float:
    return 2.0 * t**2 + 3.0 * t + 1.0


def run_task_a() -> None:
    """Task A: Numerical vs. analytical derivative of f(x) = x^2 at x = 1, 2, 3, 5, 10."""
    print("=== Task A — Derivative of f(x) = x^2 ===")
    print(f"{'x':>5} | {'Numerical':>12} | {'Analytical':>12} | {'Abs Error':>12}")
    print("-" * 50)
    for x in [1, 2, 3, 5, 10]:
        num = numerical_derivative(f_square, x)
        ana = 2.0 * x
        print(f"{x:>5} | {num:>12.6f} | {ana:>12.6f} | {abs(num - ana):>12.6e}")


def run_task_b() -> None:
    """Task B: Compare numerical and analytical derivatives for quadratic and cubic."""
    test_points = [1, 2, 3, 5]

    print("\n=== Task B — f(x) = 3x^2 + 2x + 5 (f'(x) = 6x + 2) ===")
    print(f"{'x':>5} | {'Numerical':>12} | {'Analytical':>12} | {'Abs Error':>12}")
    print("-" * 50)
    for x in test_points:
        num = numerical_derivative(f_quad, x)
        ana = 6.0 * x + 2.0
        print(f"{x:>5} | {num:>12.6f} | {ana:>12.6f} | {abs(num - ana):>12.6e}")

    print("\n=== Task B — g(x) = x^3 (g'(x) = 3x^2) ===")
    print(f"{'x':>5} | {'Numerical':>12} | {'Analytical':>12} | {'Abs Error':>12}")
    print("-" * 50)
    for x in test_points:
        num = numerical_derivative(g_cubic, x)
        ana = 3.0 * x**2
        print(f"{x:>5} | {num:>12.6f} | {ana:>12.6f} | {abs(num - ana):>12.6e}")


def run_task_c() -> None:
    """Task C: Step-size convergence experiment for f(x) = x^2 at x = 3."""
    x = 3.0
    analytical = 2.0 * x
    print("\n=== Task C — Step-Size Experiment for f(x) = x^2 at x = 3 ===")
    print(f"{'h':>10} | {'Numerical':>12} | {'Analytical':>12} | {'Abs Error':>12}")
    print("-" * 55)
    for h in [0.1, 0.01, 0.001, 0.0001]:
        num = numerical_derivative(f_square, x, h=h)
        print(f"{h:>10.4f} | {num:>12.6f} | {analytical:>12.6f} | {abs(num - analytical):>12.6e}")
    print("Observation: Forward-difference error decreases linearly with h (O(h)).")


def run_task_d() -> None:
    """Task D: Robot velocity from x(t) = 2t^2 + 3t + 1 at t = 2 s."""
    t = 2.0
    v_num = numerical_derivative(robot_position, t)
    v_ana = 4.0 * t + 3.0
    print("\n=== Task D — Robot Velocity at t = 2 s (x(t) = 2t^2 + 3t + 1) ===")
    print(f"Position x(2)       : {robot_position(t):.4f} m")
    print(f"Numerical velocity  : {v_num:.6f} m/s")
    print(f"Analytical velocity : {v_ana:.6f} m/s")
    print(f"Absolute error      : {abs(v_num - v_ana):.6e} m/s")


def main() -> None:
    run_task_a()
    run_task_b()
    run_task_c()
    run_task_d()


if __name__ == "__main__":
    main()
