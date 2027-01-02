"""Assignment 4.3 — Differentiation Rules (Symbolic SymPy & Numerical Comparison)."""

import sympy as sp


def numerical_derivative(func, x_val: float, h: float = 0.0001) -> float:
    """Approximate f'(x) using the forward finite-difference formula."""
    return float((func(x_val + h) - func(x_val)) / h)


def task_a_polynomial(x: sp.Symbol) -> sp.Expr:
    """Task A: Differentiate a polynomial, verify with SymPy, and evaluate at x = 2."""
    f = 4 * x**5 - 3 * x**3 + 6 * x**2 - 8 * x + 12

    # Power-rule derivative built from coefficients and powers, then verified via sp.diff
    df_analytical = 20 * x**4 - 9 * x**2 + 12 * x - 8
    df_sympy = sp.diff(f, x)
    verified = sp.simplify(df_sympy - df_analytical) == 0
    val_at_2 = df_sympy.subs(x, 2)

    print("=== Task A — Polynomial Differentiation ===")
    print("f(x)                =", f)
    print("Analytical f'(x)    =", df_analytical)
    print("SymPy f'(x)         =", df_sympy)
    print("SymPy matches hand  :", verified)
    print("f'(2)               =", val_at_2)
    return f


def task_b_trigonometric(x: sp.Symbol) -> None:
    """Task B: Compute g'(x), g''(x), and evaluate both at x = pi/4."""
    g = 5 * sp.sin(x) + 3 * sp.cos(x)

    # First and second symbolic derivatives
    dg = sp.diff(g, x)
    ddg = sp.diff(dg, x)

    x_eval = sp.pi / 4
    dg_exact = sp.simplify(dg.subs(x, x_eval))
    ddg_exact = sp.simplify(ddg.subs(x, x_eval))

    print("\n=== Task B — Trigonometric Differentiation ===")
    print("g(x)       =", g)
    print("g'(x)      =", dg)
    print("g''(x)     =", ddg)
    print(f"g'(pi/4)   = {dg_exact} ≈ {float(dg_exact.evalf()):.6f}")
    print(f"g''(pi/4)  = {ddg_exact} ≈ {float(ddg_exact.evalf()):.6f}")


def task_c_chain_rule(x: sp.Symbol) -> None:
    """Task C: Decompose h(x) into inner/outer functions, apply chain rule, verify."""
    u = sp.Symbol("u")
    inner_u = 2 * x**2 + 3 * x + 1
    outer_g = u**3
    h = outer_g.subs(u, inner_u)

    # Apply chain rule explicitly: (dg/du)|_{u=inner} * (du/dx)
    dg_du = sp.diff(outer_g, u).subs(u, inner_u)
    du_dx = sp.diff(inner_u, x)
    dh_chain = dg_du * du_dx

    # Direct symbolic differentiation for verification
    dh_sympy = sp.diff(h, x)
    verified = sp.simplify(dh_chain - dh_sympy) == 0

    print("\n=== Task C — Chain Rule ===")
    print("Outer g(u)         =", outer_g)
    print("Inner u(x)         =", inner_u)
    print("h(x) = g(u(x))     =", h)
    print("Chain rule h'(x)   =", dh_chain)
    print("SymPy sp.diff h'(x)=", dh_sympy)
    print("Expressions match  :", verified)


def task_d_joint_motion(t: sp.Symbol) -> None:
    """Task D: Compute angular velocity and acceleration of theta(t) = 3*sin(2*t) + t^2."""
    theta = 3 * sp.sin(2 * t) + t**2

    # First derivative -> angular velocity; second derivative -> angular acceleration
    omega = sp.diff(theta, t)
    alpha = sp.diff(omega, t)

    omega_1 = omega.subs(t, 1)
    alpha_1 = alpha.subs(t, 1)

    print("\n=== Task D — Robot Joint Motion ===")
    print("theta(t) =", theta)
    print("omega(t) =", omega)
    print("alpha(t) =", alpha)
    print("At t = 1 s:")
    print(f"  omega(1) = {omega_1} ≈ {float(omega_1.evalf()):.6f} rad/s")
    print(f"  alpha(1) = {alpha_1} ≈ {float(alpha_1.evalf()):.6f} rad/s^2")


def task_e_numerical_vs_symbolic(f: sp.Expr, x: sp.Symbol, h: float = 0.0001) -> None:
    """Task E: Compare SymPy analytical derivative vs. forward-difference numerical values."""
    df_sym = sp.diff(f, x)
    f_num = sp.lambdify(x, f, modules="math")
    df_num = sp.lambdify(x, df_sym, modules="math")

    print(f"\n=== Task E — Numerical vs. Symbolic Differentiation (h = {h}) ===")
    print(f"{'x':>4} | {'Symbolic f\'(x)':>16} | {'Numerical f\'(x)':>16} | {'Absolute Error':>14}")
    print("-" * 60)
    for x_val in [1, 2, 3]:
        sym_val = float(df_num(x_val))
        num_val = numerical_derivative(f_num, float(x_val), h=h)
        abs_err = abs(num_val - sym_val)
        print(f"{x_val:>4} | {sym_val:>16.6f} | {num_val:>16.6f} | {abs_err:>14.6e}")


def main() -> None:
    x, t = sp.symbols("x t")
    f_poly = task_a_polynomial(x)
    task_b_trigonometric(x)
    task_c_chain_rule(x)
    task_d_joint_motion(t)
    task_e_numerical_vs_symbolic(f_poly, x, h=0.0001)


if __name__ == "__main__":
    main()
