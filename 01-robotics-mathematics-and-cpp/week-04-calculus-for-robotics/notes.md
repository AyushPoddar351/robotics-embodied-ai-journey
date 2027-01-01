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
