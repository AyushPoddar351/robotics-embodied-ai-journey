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

### Configuration Comparison ($L_1 = 1.0$, $L_2 = 1.0$)

| Configuration | $(\theta_1, \theta_2)$ | End-Effector $(x, y)$ | Reach $r = \sqrt{x^2 + y^2}$ |
|---|---|---|---|
| Baseline | $(30^\circ, 45^\circ)$ | $(1.1248, 1.4659)$ | $1.8478$ |
| Base rotated | $(45^\circ, 45^\circ)$ | $(0.7071, 1.7071)$ | $1.8478$ |
| Elbow bent | $(30^\circ, 90^\circ)$ | $(0.3660, 1.3660)$ | $1.4142$ |

- **Changing $\theta_1$ alone** rotates the entire arm rigidly around the base, preserving radial reach $r$.
- **Increasing $\theta_2$** from $45^\circ$ to $90^\circ$ folds the elbow inward, reducing radial reach $r$.
