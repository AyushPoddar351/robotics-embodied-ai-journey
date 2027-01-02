# Week 04 — Calculus for Robotics

Derivatives, velocity and acceleration from motion data, and numerical differentiation and integration methods for robotics using Python.

## Topics Covered

- Finite-difference numerical derivatives: $f'(x) \approx \frac{f(x + h) - f(x)}{h}$
- Comparing numerical approximations against exact analytical derivatives
- Step-size convergence ($O(h)$ error scaling) and computing robot velocity from position $x(t)$
- Plotting position, velocity, and acceleration trajectories over time with NumPy and Matplotlib
- Symbolic differentiation rules (polynomial, trigonometric, chain rule, and joint motion) using SymPy
- Multivariable partial derivatives, gradients, and mixed partial symmetry ($\frac{\partial^2 f}{\partial x \partial y} = \frac{\partial^2 f}{\partial y \partial x}$) using SymPy and NumPy
- Comparing forward, backward, and central finite-difference schemes ($O(h)$ vs. $O(h^2)$)
- Numerical integration (left Riemann sum, trapezoidal rule, integrating IMU acceleration, and Euler differential-drive odometry)

## Folder Structure

- `README.md` — Week 04 overview and usage instructions.
- `notes.md` — Mathematical notes and examples for calculus in robotics.
- `examples/`
  - `numerical_derivative.py` — Approximates the derivative of $f(x) = x^2$ at $x = 3$ using forward finite differences ($h = 0.0001$) and compares it against the analytical derivative $2x$.
  - `position_velocity_acceleration.py` — Computes and plots position $x(t) = 2t^2 + 3t + 1$, velocity $v(t) = 4t + 3$, and constant acceleration $a(t) = 4.0\text{ m/s}^2$ over $t \in [0, 4]\text{ s}$.
  - `differentiation_rules.py` — Demonstrates symbolic differentiation in SymPy across polynomial, trigonometric, chain-rule, and sinusoidal robot joint motion examples.
  - `partial_derivatives.py` — Computes first-order, second-order, and mixed partial derivatives of $f(x, y) = x^2 + 3xy + 2y^2$, evaluates $\nabla f(2, 1) = [7, 10]^T$, and asserts mixed partial equality.
  - `numerical_differentiation_methods.py` — Compares forward, backward, and central difference approximations on $f(x) = x^2$ at $x = 2.0, h = 0.1$.
  - `numerical_integration.py` — Implements left Riemann and trapezoidal integration for displacement, Euler acceleration integration for velocity, and 10-step differential-drive pose odometry.
- `assignments/`
  - `assignment_4_1_derivatives.py` — Assignment 4.1 covering finite-difference derivatives on $x^2$, $3x^2+2x+5$, and $x^3$, a step-size experiment ($h \in \{0.1, 0.01, 0.001, 0.0001\}$), and robot velocity from $x(t) = 2t^2 + 3t + 1$ at $t = 2\text{ s}$.
  - `assignment_4_2_position_velocity_acceleration.py` — Assignment 4.2 covering analytical differentiation ($3t^2+4t+2$), constant-acceleration kinematics, direction-reversal analysis ($t^2-6t+5$), 2D velocity/acceleration vectors, and labeled motion plots (`task_a_motion_plots.png`).
  - `assignment_4_3_differentiation_rules.py` — Assignment 4.3 covering symbolic polynomial, trigonometric, chain-rule, and robot joint differentiation in SymPy, plus a numerical forward-difference error comparison ($h = 0.0001$).
  - `assignment_4_4_partial_derivatives.py` — Assignment 4.4 covering first-order partials, gradient magnitude, second-order mixed partials, deriving the Week 3 2-link Jacobian symbolically, and numerical gradient verification ($h = 0.0001$).
  - `assignment_4_5_numerical_differentiation.py` — Assignment 4.5 comparing forward, backward, and central differences across step sizes, computing discrete velocity/acceleration from position data, and testing noise amplification with a fixed seed.
  - `assignment_4_6_numerical_integration.py` — Assignment 4.6 comparing left Riemann vs. trapezoidal displacement (`[2, 3, 4, 5, 6]`), integrating acceleration to velocity, running 20-step differential-drive odometry, and plotting velocity, position, and 2D trajectory (`integration_plots.png`).

## Running the Examples

```bash
python3 examples/numerical_derivative.py
python3 examples/position_velocity_acceleration.py
python3 examples/differentiation_rules.py
python3 examples/partial_derivatives.py
python3 examples/numerical_differentiation_methods.py
python3 examples/numerical_integration.py
python3 assignments/assignment_4_1_derivatives.py
python3 assignments/assignment_4_2_position_velocity_acceleration.py
python3 assignments/assignment_4_3_differentiation_rules.py
python3 assignments/assignment_4_4_partial_derivatives.py
python3 assignments/assignment_4_5_numerical_differentiation.py
python3 assignments/assignment_4_6_numerical_integration.py
```
