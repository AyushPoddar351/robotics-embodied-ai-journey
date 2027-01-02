"""Assignment 4.4 — Partial Derivatives, Gradients, and Jacobian Derivation."""

import numpy as np
import sympy as sp


def task_a_first_order_partials(x: sp.Symbol, y: sp.Symbol) -> tuple[sp.Expr, np.ndarray]:
    """Task A: Compute first-order partial derivatives of f(x, y) at (2, 3)."""
    f = 4 * x**2 + 5 * x * y + 3 * y**2
    df_dx = sp.diff(f, x)
    df_dy = sp.diff(f, y)

    point = {x: 2, y: 3}
    grad_at_point = np.array([float(df_dx.subs(point)), float(df_dy.subs(point))])

    print("=== Task A — First-Order Partial Derivatives ===")
    print("f(x, y) =", f)
    print("df/dx   =", df_dx)
    print("df/dy   =", df_dy)
    print(f"At (2, 3): df/dx = {grad_at_point[0]:.4f}, df/dy = {grad_at_point[1]:.4f}")
    return f, grad_at_point


def task_b_gradient_vector(x: sp.Symbol, y: sp.Symbol) -> None:
    """Task B: Compute gradient vector and magnitude of g(x, y) at (1, 2)."""
    g = x**3 + 2 * x * y + y**2
    grad_g_sym = [sp.diff(g, x), sp.diff(g, y)]

    point = {x: 1, y: 2}
    grad_g = np.array([float(expr.subs(point)) for expr in grad_g_sym])
    magnitude = float(np.linalg.norm(grad_g))

    print("\n=== Task B — Gradient Vector ===")
    print("g(x, y)       =", g)
    print("grad g(x, y)  =", grad_g_sym)
    print("At (1, 2)     =", grad_g)
    print(f"Magnitude     = {magnitude:.6f}")


def task_c_second_order_partials(x: sp.Symbol, y: sp.Symbol) -> None:
    """Task C: Compute second-order and mixed partial derivatives and verify equality."""
    h = x**2 + 4 * x * y + 3 * y**2
    hx = sp.diff(h, x)
    hy = sp.diff(h, y)

    hxx = sp.diff(hx, x)
    hyy = sp.diff(hy, y)
    hxy = sp.diff(hx, y)
    hyx = sp.diff(hy, x)
    mixed_equal = sp.simplify(hxy - hyx) == 0

    print("\n=== Task C — Second-Order Partial Derivatives ===")
    print("h(x, y) =", h)
    print("h_xx    =", hxx)
    print("h_yy    =", hyy)
    print("h_xy    =", hxy)
    print("h_yx    =", hyx)
    print("Mixed partial derivatives equal (h_xy == h_yx):", mixed_equal)


def task_d_robot_jacobian() -> None:
    """Task D: Derive the 2-link planar Jacobian via partial derivatives and compare with Week 3."""
    t1, t2 = sp.symbols("theta1 theta2")
    L1, L2 = 2.0, 1.5

    x_fk = L1 * sp.cos(t1) + L2 * sp.cos(t1 + t2)
    y_fk = L1 * sp.sin(t1) + L2 * sp.sin(t1 + t2)

    dx_dt1 = sp.diff(x_fk, t1)
    dx_dt2 = sp.diff(x_fk, t2)
    dy_dt1 = sp.diff(y_fk, t1)
    dy_dt2 = sp.diff(y_fk, t2)

    J_sym = sp.Matrix([
        [dx_dt1, dx_dt2],
        [dy_dt1, dy_dt2],
    ])

    t1_rad = float(np.radians(30.0))
    t2_rad = float(np.radians(45.0))
    J_eval = np.array(J_sym.subs({t1: t1_rad, t2: t2_rad}).evalf(), dtype=float)

    # Week 3 analytical Jacobian formula for comparison
    J_week3 = np.array([
        [-L1 * np.sin(t1_rad) - L2 * np.sin(t1_rad + t2_rad), -L2 * np.sin(t1_rad + t2_rad)],
        [L1 * np.cos(t1_rad) + L2 * np.cos(t1_rad + t2_rad), L2 * np.cos(t1_rad + t2_rad)],
    ])

    print("\n=== Task D — 2-Link Robot Jacobian from Partial Derivatives ===")
    print("dx/dtheta1 =", dx_dt1)
    print("dx/dtheta2 =", dx_dt2)
    print("dy/dtheta1 =", dy_dt1)
    print("dy/dtheta2 =", dy_dt2)
    print("\nEvaluated Jacobian at (30°, 45°):")
    print(J_eval)
    print("\nWeek 3 Jacobian at (30°, 45°):")
    print(J_week3)
    print("Matches Week 3 Jacobian (np.allclose):", np.allclose(J_eval, J_week3))


def task_e_numerical_gradient(f: sp.Expr, x: sp.Symbol, y: sp.Symbol, grad_analytical: np.ndarray, h: float = 0.0001) -> None:
    """Task E: Compare SymPy analytical gradient against forward finite differences at (2, 3)."""
    f_num = sp.lambdify((x, y), f, modules="numpy")
    x0, y0 = 2.0, 3.0

    df_dx_num = (f_num(x0 + h, y0) - f_num(x0, y0)) / h
    df_dy_num = (f_num(x0, y0 + h) - f_num(x0, y0)) / h
    grad_num = np.array([float(df_dx_num), float(df_dy_num)])

    abs_err = np.abs(grad_num - grad_analytical)
    print(f"\n=== Task E — Numerical Gradient Verification at (2, 3) (h = {h}) ===")
    print("Analytical gradient:", grad_analytical)
    print("Numerical gradient :", grad_num)
    print("Absolute error     :", abs_err)
    print("np.allclose (atol=1e-3):", np.allclose(grad_num, grad_analytical, atol=1e-3))


def main() -> None:
    x, y = sp.symbols("x y")
    f_expr, grad_a = task_a_first_order_partials(x, y)
    task_b_gradient_vector(x, y)
    task_c_second_order_partials(x, y)
    task_d_robot_jacobian()
    task_e_numerical_gradient(f_expr, x, y, grad_a, h=0.0001)


if __name__ == "__main__":
    main()
