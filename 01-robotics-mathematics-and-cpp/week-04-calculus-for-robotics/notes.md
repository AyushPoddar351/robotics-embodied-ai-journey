# Calculus for Robotics Notes

## 1. Numerical Differentiation via Finite Differences (`examples/numerical_derivative.py`)

For a small step size $h$, the forward finite-difference approximation of the derivative $f'(x)$ is:

$$
f'(x) \approx \frac{f(x + h) - f(x)}{h}
$$

For $f(x) = x^2$ at $x = 3$ with $h = 0.0001$:
- **Analytical derivative:** $f'(3) = 2x = 6$
- **Numerical approximation:** $\frac{(3 + 0.0001)^2 - 3^2}{0.0001} = 6.0001$

The small truncation error ($0.0001 = h$) arises from using a finite step $h > 0$ rather than taking the exact limit $\lim_{h \to 0}$.

## 2. Step-Size Convergence & Robot Velocity (`assignments/assignment_4_1_derivatives.py`)

- **Linear ($O(h)$) error scaling:** For $f(x) = x^2$ at $x = 3$, the forward-difference approximation is $\frac{(3+h)^2 - 9}{h} = 6 + h$, so shrinking $h$ from `0.1` → `0.01` → `0.001` → `0.0001` reduces the error by a factor of `10` each step (`0.1` → `0.01` → `0.001` → `0.0001`).
- **Velocity from position:** Given $x(t) = 2t^2 + 3t + 1$, instantaneous velocity is $v(t) = \frac{dx}{dt} = 4t + 3$. At $t = 2\text{ s}$, $v(2) = 11\text{ m/s}$ (numerically `11.000200 m/s` at $h = 0.0001$).

## 3. Position, Velocity, and Acceleration (`examples/position_velocity_acceleration.py`)

Successive time derivatives relate position, velocity, and acceleration:

$$
x(t) = 2t^2 + 3t + 1, \qquad
v(t) = \frac{dx}{dt} = 4t + 3, \qquad
a(t) = \frac{dv}{dt} = \frac{d^2 x}{dt^2} = 4\text{ m/s}^2
$$

At $t = 2\text{ s}$: $x = 15.00\text{ m}$, $v = 11.00\text{ m/s}$, and $a = 4.00\text{ m/s}^2$.

### Constant Acceleration, Direction Reversal & 2D Vectors (`assignments/assignment_4_2_position_velocity_acceleration.py`)

- **Constant acceleration:** $x(t) = x_0 + v_0 t + \frac{1}{2}a t^2$, $v(t) = v_0 + a t$.
- **Direction reversal:** $v(t) = 0$ marks a momentary stop (for $x(t) = t^2 - 6t + 5$, $v(3) = 0$: moving negatively for $t < 3\text{ s}$ and positively for $t > 3\text{ s}$).
- **2D motion:** differentiate each coordinate independently: $\mathbf{v}(t) = [\dot{x}(t), \dot{y}(t)]^T$, $\mathbf{a}(t) = [\ddot{x}(t), \ddot{y}(t)]^T$.

## 4. Symbolic Differentiation Rules with SymPy (`examples/differentiation_rules.py`)

SymPy (`sp.diff`) computes exact symbolic derivatives without finite-difference truncation error:

| Function | Derivative | Rule |
|---|---|---|
| $3x^4 + 5x^2 - 7x + 10$ | $12x^3 + 10x - 7$ | Power & sum rules |
| $3\sin x + 2\cos x$ | $3\cos x - 2\sin x$ | Trigonometric derivatives |
| $(3x + 2)^4$ | $12(3x + 2)^3$ | Chain rule |
| $\theta(t) = 2\sin(3t)$ | $\omega(t) = 6\cos(3t)$, $\alpha(t) = -18\sin(3t)$ | Chain rule for joint motion |

### Symbolic vs. Numerical Differentiation (`assignments/assignment_4_3_differentiation_rules.py`)

- **Chain rule decomposition:** For $h(x) = g(u(x)) = (2x^2 + 3x + 1)^3$, with $g(u) = u^3$ and $u(x) = 2x^2 + 3x + 1$, $h'(x) = 3(2x^2 + 3x + 1)^2(4x + 3)$.
- **Exact vs. finite-difference comparison:** Evaluating `sp.diff` via `sp.lambdify` gives exact reference derivatives to measure forward-difference truncation error ($h = 0.0001$) on $4x^5 - 3x^3 + 6x^2 - 8x + 12$ at $x = 1, 2, 3$.

## 5. Partial Derivatives & Gradients (`examples/partial_derivatives.py`)

For a multivariable function $f(x, y) = x^2 + 3xy + 2y^2$:
- **Gradient vector:** $\nabla f(x, y) = \begin{bmatrix} \frac{\partial f}{\partial x} \\ \frac{\partial f}{\partial y} \end{bmatrix} = \begin{bmatrix} 2x + 3y \\ 3x + 4y \end{bmatrix}$, which evaluates to $[7, 10]^T$ at $(2, 1)$.
- **Clairaut's theorem (mixed partials):** for smooth functions, $\frac{\partial^2 f}{\partial x \partial y} = \frac{\partial^2 f}{\partial y \partial x} = 3$.
- **Jacobian as partial derivatives (`assignments/assignment_4_4_partial_derivatives.py`):** Differentiating $x(\theta_1, \theta_2)$ and $y(\theta_1, \theta_2)$ with respect to $\theta_1, \theta_2$ produces the exact 2×2 manipulator Jacobian from Week 3.

## 6. Finite-Difference Schemes (`examples/numerical_differentiation_methods.py`)

Comparing the three standard numerical derivative formulas at step size $h$:
- **Forward difference ($O(h)$):** $\frac{f(x+h) - f(x)}{h}$
- **Backward difference ($O(h)$):** $\frac{f(x) - f(x-h)}{h}$
- **Central difference ($O(h^2)$):** $\frac{f(x+h) - f(x-h)}{2h}$

At $x = 2.0, h = 0.1$ on $f(x) = x^2$ (exact $f'(2) = 4.0$): Forward gives `4.1` (`err = 0.1`), Backward gives `3.9` (`err = 0.1`), and Central gives `4.0` (`err ≈ 0.0`).

- **Error scaling & noise (`assignments/assignment_4_5_numerical_differentiation.py`):** Central difference scales at $O(h^2)$ while one-sided differences scale at $O(h)$. On discrete sensor streams, differentiating once amplifies position noise by $\sim 1/\Delta t$ (velocity) and differentiating twice amplifies it by $\sim 1/\Delta t^2$ (acceleration).

## 7. Numerical Integration & Odometry (`examples/numerical_integration.py`)

Integration accumulates motion over discrete samples separated by $\Delta t$:
- **Left Riemann sum:** $\sum_{i=0}^{n-2} v_i \, \Delta t$
- **Trapezoidal rule (second-order accurate):** $\sum_{i=0}^{n-2} \frac{v_i + v_{i+1}}{2} \, \Delta t$
- **Acceleration → velocity:** $v_{k+1} = v_k + a_k \, \Delta t$
- **Differential-drive pose integration:** $x_{k+1} = x_k + v\cos\theta_k\,\Delta t$, $y_{k+1} = y_k + v\sin\theta_k\,\Delta t$, $\theta_{k+1} = \theta_k + \omega\,\Delta t$.
- **Why trapezoidal beats left Riemann (`assignments/assignment_4_6_numerical_integration.py`):** On an increasing ramp like `[2, 3, 4, 5, 6]` at `dt = 0.1 s`, left Riemann underestimates displacement (`1.4 m`), whereas trapezoidal averages interval endpoints and recovers the exact linear-ramp displacement (`1.6 m`).
