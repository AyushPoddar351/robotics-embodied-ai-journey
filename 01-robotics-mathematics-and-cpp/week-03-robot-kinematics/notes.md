# Robot Kinematics Notes

## 1. Robot Anatomy: Links & Joints

A robotic manipulator consists of rigid **links** connected by **joints**:
- **Revolute joint (`R`)**: rotates around a single axis (**1 rotational DOF**), e.g., a robotic elbow or wrist rotation.
- **Prismatic joint (`P`)**: slides linearly along a single axis (**1 translational DOF**), e.g., a linear actuator or linear rail.

## 2. Degrees of Freedom (DOF)

For an open-chain mechanism, each independent single-axis joint contributes `1` DOF:

| Robot Type | Joint Structure | Independent DOFs |
|---|---|---|
| Planar 2-link arm | `RR` (2 revolute) | 2 |
| 3-DOF rotary arm | `RRR` (3 revolute) | 3 |
| Cartesian / gantry robot | `PPP` (3 linear axes) | 3 |
| 6-DOF industrial arm | `6R` (6 revolute) | 6 |

In `examples/robot_dof.py`, `RobotArm` tracks `joint_types`, computes `dof = len(joint_types)`, and validates configuration vectors against `self.dof`.

## 3. 2-Link Planar Forward Kinematics (`assignment_3_1_robot_anatomy.py`)

Given link lengths $L_1, L_2$ and joint angles $\theta_1, \theta_2$ (measured relative to the previous link):

$$
x = L_1 \cos(\theta_1) + L_2 \cos(\theta_1 + \theta_2)
$$

$$
y = L_1 \sin(\theta_1) + L_2 \sin(\theta_1 + \theta_2)
$$

Note that link 2's global angle is $\theta_1 + \theta_2$ because joint 2 rotates relative to link 1.

### Configuration Comparison ($L_1 = 2.0$, $L_2 = 1.5$)

| Configuration | $(\theta_1, \theta_2)$ | End-Effector $(x, y)$ | Reach $r = \sqrt{x^2 + y^2}$ |
|---|---|---|---|
| Baseline | $(30^\circ, 45^\circ)$ | $(2.1203, 2.4489)$ | $3.2392$ |
| Base rotated | $(45^\circ, 45^\circ)$ | $(1.4142, 2.9142)$ | $3.2392$ |
| Elbow bent | $(30^\circ, 90^\circ)$ | $(0.9821, 2.2990)$ | $2.5000$ |

- **Changing $\theta_1$ alone** rotates the entire arm rigidly around the base, preserving radial reach $r$.
- **Increasing $\theta_2$** from $45^\circ$ to $90^\circ$ folds the elbow inward, reducing radial reach $r$.

## 4. Homogeneous Matrix Forward Kinematics (`examples/planar_forward_kinematics.py`)

We can also compute the 2-link end-effector pose using `SE(2)` homogeneous transforms $T_{02} = T_{01} \, T_{12}$, where each link frame rotates by its joint angle $\theta_i$ and translates by $(L_i \cos\theta_i, L_i \sin\theta_i)$ relative to the previous frame:

$$
T_{01} = \begin{bmatrix} \cos\theta_1 & -\sin\theta_1 & L_1\cos\theta_1 \\ \sin\theta_1 & \cos\theta_1 & L_1\sin\theta_1 \\ 0 & 0 & 1 \end{bmatrix}, \qquad
T_{12} = \begin{bmatrix} \cos\theta_2 & -\sin\theta_2 & L_2\cos\theta_2 \\ \sin\theta_2 & \cos\theta_2 & L_2\sin\theta_2 \\ 0 & 0 & 1 \end{bmatrix}
$$

The resulting matrix $T_{02}$ directly gives:
- End-effector position in `T02[:2, 2]` → `(2.1203, 2.4489)` for $L_1=2.0, L_2=1.5, \theta_1=30^\circ, \theta_2=45^\circ$
- End-effector orientation $\theta_1 + \theta_2 = \operatorname{atan2}(T_{02}[1,0], T_{02}[0,0])$ → `75.00°`

### Assignment 3.2 Validation & Experiments (`assignment_3_2_transformation_fk.py`)

Both the `SE(2)` matrix multiplication ($T_{02} = T_{01} T_{12}$) and direct trigonometric equations agree across all configurations (`np.allclose()` is `True`):

| Config | $\theta_1$ | $\theta_2$ | $X$ | $Y$ | Orientation |
|---|---|---|---|---|---|
| A | $0^\circ$ | $0^\circ$ | `3.5000` | `0.0000` | `0.00°` |
| B | $45^\circ$ | $45^\circ$ | `1.4142` | `2.9142` | `90.00°` |
| C | $90^\circ$ | $0^\circ$ | `0.0000` | `3.5000` | `90.00°` |
| D | $30^\circ$ | $90^\circ$ | `0.9821` | `2.2990` | `120.00°` |
| E | $-30^\circ$ | $60^\circ$ | `3.0311` | `-0.2500` | `30.00°` |

## 5. 2-Link Planar Inverse Kinematics (`examples/planar_inverse_kinematics.py`)

Given target $(x, y)$ and link lengths $L_1, L_2$, first check reachability ($r = \sqrt{x^2 + y^2}$):

$$
|L_1 - L_2| \le r \le L_1 + L_2
$$

Using the law of cosines:

$$
D = \frac{x^2 + y^2 - L_1^2 - L_2^2}{2 L_1 L_2}, \qquad
\theta_2 = \arccos(\operatorname{clip}(D, -1, 1))
$$

The elbow-down branch takes $\theta_2 \ge 0$ and computes:

$$
\theta_1 = \operatorname{atan2}(y, x) - \operatorname{atan2}(L_2 \sin\theta_2, \; L_1 + L_2 \cos\theta_2)
$$

For $(x, y) = (2.1203, 2.4489)$ with $L_1 = 2.0, L_2 = 1.5$, this recovers $(\theta_1, \theta_2) \approx (30.00^\circ, 45.00^\circ)$.

### Elbow-Up vs. Elbow-Down & Reachability (`assignment_3_3_inverse_kinematics.py`)

- **Two IK branches:** $\theta_2 = +\arccos(D)$ gives the **elbow-down** solution, while $\theta_2 = -\arccos(D)$ gives the **elbow-up** solution; both map via FK to the same target $(x, y)$ (e.g., for $(2.0, 1.0)$: $(-14.4381^\circ, 102.0247^\circ)$ vs. $(67.5683^\circ, -102.0247^\circ)$).
- **Workspace limits ($L_1 = 2.0, L_2 = 1.5$):** reachable radius $r \in [0.5, 3.5]$. Targets `(2.0, 1.0)`, `(1.0, 2.0)`, and `(3.0, 0.0)` are reachable and pass FK verification; `(4.0, 0.0)` ($r > 3.5$) and `(0.0, 0.0)` ($r < 0.5$) return `None`.

## 6. Velocity Kinematics & Manipulator Jacobian (`examples/jacobian_2link.py`)

Differentiating the 2-link forward kinematics gives the $2 \times 2$ Jacobian relating joint velocities $\dot{\theta} = [\dot{\theta}_1, \dot{\theta}_2]^T$ (rad/s) to end-effector linear velocity $\dot{x} = [\dot{x}, \dot{y}]^T$:

$$
J(\theta_1, \theta_2) = \begin{bmatrix}
-L_1 \sin\theta_1 - L_2 \sin(\theta_1 + \theta_2) & -L_2 \sin(\theta_1 + \theta_2) \\
L_1 \cos\theta_1 + L_2 \cos(\theta_1 + \theta_2) & L_2 \cos(\theta_1 + \theta_2)
\end{bmatrix}, \qquad
\dot{x} = J \, \dot{\theta}
$$

Its determinant is $\det(J) = L_1 L_2 \sin(\theta_2)$, so singularities occur when $\theta_2 = 0^\circ$ (fully extended) or $\theta_2 = \pm 180^\circ$ (fully folded). For $L_1=2.0, L_2=1.5, \theta_1=30^\circ, \theta_2=45^\circ$, $\det(J) \approx 2.1213 \neq 0$ (non-singular).

### Numerical Validation & Singularity Table (`assignment_3_4_differential_kinematics.py`)

- Perturbing each joint angle by $\epsilon = 10^{-5}\text{ rad}$ and computing $(p(\theta + \epsilon) - p(\theta))/\epsilon$ matches the analytical Jacobian via `np.allclose()`.
- Singularity check for $L_1 = 2.0, L_2 = 1.5$:

| $\theta_2$ | $\det(J)$ | Singular? | Physical Meaning |
|---|---|---|---|
| $0^\circ$ | `0.0000` | Yes | Arm fully extended; links collinear |
| $45^\circ$ | `2.1213` | No | Full 2D end-effector velocity control |
| $90^\circ$ | `3.0000` | No | Peak manipulability ($\det(J) = L_1 L_2$) |
| $180^\circ$ | `0.0000` | Yes | Arm fully folded back; links collinear |

## 7. Differential-Drive Kinematics (`examples/differential_drive.py`)

For a differential-drive robot with track width $L$ and left/right wheel linear velocities $v_L, v_R$:

- **Forward kinematics (wheel → body):**

  $$v = \frac{v_R + v_L}{2}, \qquad \omega = \frac{v_R - v_L}{L}$$

- **Inverse kinematics (body → wheel):**

  $$v_L = v - \frac{L \, \omega}{2}, \qquad v_R = v + \frac{L \, \omega}{2}$$

- **World-frame velocity (at heading $\theta$):**

  $$\dot{x} = v \cos\theta, \qquad \dot{y} = v \sin\theta, \qquad \dot{\theta} = \omega$$

With $L = 0.4\text{ m}$, $v = 1.0\text{ m/s}$, and $\omega = 0.5\text{ rad/s}$, the wheel speeds are $v_L = 0.9\text{ m/s}$ and $v_R = 1.1\text{ m/s}$.

- **From wheel angular rates ($\omega_L, \omega_R$ in rad/s) with wheel radius $r$:**

  $$v_L = r\,\omega_L, \qquad v_R = r\,\omega_R$$

  For $r = 0.05\text{ m}, L = 0.4\text{ m}, \omega_L = 10\text{ rad/s}, \omega_R = 20\text{ rad/s}$ (`assignment_3_5_differential_drive.py`), $(v_L, v_R) = (0.5, 1.0)\text{ m/s}$, giving $v = 0.75\text{ m/s}$ and $\omega = 1.25\text{ rad/s}$.

## 8. Pose Integration & Trajectory Simulation (`examples/differential_drive_simulation.py`)

Given body velocity $(v, \omega)$ and current pose $(x_k, y_k, \theta_k)$, **Forward Euler integration** over timestep $\Delta t$ updates the robot pose as:

$$
x_{k+1} = x_k + v \cos(\theta_k) \, \Delta t, \qquad
y_{k+1} = y_k + v \sin(\theta_k) \, \Delta t, \qquad
\theta_{k+1} = \theta_k + \omega \, \Delta t
$$

Simulating $v_L = 0.9\text{ m/s}, v_R = 1.1\text{ m/s}, L = 0.4\text{ m}$ (`v = 1.0 m/s, \omega = 0.5 rad/s`) for $5\text{ s}$ at $\Delta t = 0.01\text{ s}$ traces a circular arc ending around $\theta \approx 2.5\text{ rad}$ ($143.24^\circ$).

### Odometry Updates & Drift (`assignment_3_6_motion_integration_odometry.py`)

Using left/right wheel displacement increments $(\Delta s_L, \Delta s_R)$ over track width $b$:

$$
\Delta s = \frac{\Delta s_R + \Delta s_L}{2}, \qquad
\Delta\theta = \frac{\Delta s_R - \Delta s_L}{b}
$$

- **Step size matters:** Decreasing $\Delta t$ from `0.1 s` to `0.01 s` reduces Forward Euler integration lag on curved paths.
- **Equal axis scaling:** Keeping `1:1` aspect ratio on `X–Y` plots prevents circular paths from appearing stretched and preserves true turn geometry.
- **Dead-reckoning drift:** Even small wheel-radius biases or slip accumulate over a closed path (such as a `2 m` square), preventing real odometry from returning exactly to $(0, 0, 0)$.
