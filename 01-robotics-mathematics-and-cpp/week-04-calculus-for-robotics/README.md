# Week 04 — Calculus for Robotics

Derivatives, velocity and acceleration from motion data, and numerical differentiation and integration methods for robotics using Python.

## Topics Covered

- Finite-difference numerical derivatives: $f'(x) \approx \frac{f(x + h) - f(x)}{h}$
- Comparing numerical approximations against exact analytical derivatives
- Step-size convergence ($O(h)$ error scaling) and computing robot velocity from position $x(t)$

## Folder Structure

- `README.md` — Week 04 overview and usage instructions.
- `notes.md` — Mathematical notes and examples for calculus in robotics.
- `examples/`
  - `numerical_derivative.py` — Approximates the derivative of $f(x) = x^2$ at $x = 3$ using forward finite differences ($h = 0.0001$) and compares it against the analytical derivative $2x$.
- `assignments/`
  - `assignment_4_1_derivatives.py` — Assignment 4.1 covering finite-difference derivatives on $x^2$, $3x^2+2x+5$, and $x^3$, a step-size experiment ($h \in \{0.1, 0.01, 0.001, 0.0001\}$), and robot velocity from $x(t) = 2t^2 + 3t + 1$ at $t = 2\text{ s}$.

## Running the Examples

```bash
python3 examples/numerical_derivative.py
python3 assignments/assignment_4_1_derivatives.py
```
