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
