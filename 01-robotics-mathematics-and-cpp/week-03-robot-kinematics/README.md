# Week 03 — Robot Kinematics

Robot anatomy (links, revolute and prismatic joints), degrees of freedom (DOF), joint configurations, and 2-link planar forward kinematics using Python and NumPy.

## Topics Covered

- Links, joints, and kinematic chains
- Joint classification: Revolute (`R`, rotational 1 DOF) vs. Prismatic (`P`, translational 1 DOF)
- Degrees of freedom (DOF) analysis across `2R`, `3R`, `3P` (Cartesian), and `6R` robots
- Representing robot joint configurations in Python (`RobotArm`)
- 2-link planar forward kinematics: $x = L_1 \cos\theta_1 + L_2 \cos(\theta_1 + \theta_2)$, $y = L_1 \sin\theta_1 + L_2 \sin(\theta_1 + \theta_2)$
- 2-link planar inverse kinematics using the law of cosines, reachability checks ($|L_1 - L_2| \le r \le L_1 + L_2$), and elbow-down joint angle recovery
- 2-link planar Jacobian ($J$), velocity kinematics ($\dot{x} = J \dot{\theta}$), and singularity check via $\det(J)$
- Differential-drive mobile robot kinematics (wheel-to-body FK, body-to-wheel IK, and body-to-world velocities)
- Forward Euler pose integration and trajectory simulation (`simulate_robot`) for differential-drive motion

## Folder Structure

- `README.md` — Week 03 overview and usage instructions.
- `notes.md` — Mathematical and conceptual notes for robot anatomy, DOF, and planar forward kinematics.
- `examples/`
  - `robot_dof.py` — `RobotArm` class modeling joint types, DOF count, and joint configuration arrays (`["Revolute", "Revolute", "Revolute"]` at `[30, 45, -20]`).
  - `planar_forward_kinematics.py` — Matrix-based 2-link planar forward kinematics (`T02 = T01 @ T12`) computing end-effector position `(2.1203, 2.4489)` and orientation `75.00°` for `L1=2.0, L2=1.5, θ1=30°, θ2=45°`.
  - `planar_inverse_kinematics.py` — Analytical 2-link planar inverse kinematics (`inverse_kinematics_2link`) recovering elbow-down joint angles `(30°, 45°)` from `(2.1203, 2.4489)` with reachability bounds.
  - `jacobian_2link.py` — Computes the 2×2 planar manipulator Jacobian $J$, maps joint velocities `[0.1, 0.2] rad/s` to end-effector velocity $\dot{x} = J\dot{\theta}$, and prints $\det(J)$.
  - `differential_drive.py` — Implements differential-drive `forward_kinematics`, `inverse_kinematics`, and `world_velocity` (`track_width=0.4`, `v=1.0 m/s`, `omega=0.5 rad/s`, `theta=30°`).
  - `differential_drive_simulation.py` — Simulates a 5-second differential-drive trajectory (`v_left=0.9, v_right=1.1, dt=0.01s`) using Forward Euler pose integration (`integrate_pose`).
- `assignments/`
  - `assignment_3_1_robot_anatomy.py` — Assignment 3.1 covering joint classification (Task A), DOF analysis (Task B), and 2-link forward kinematics comparisons across `(30°, 45°)`, `(45°, 45°)`, and `(30°, 90°)` (Task C).
  - `assignment_3_2_transformation_fk.py` — Assignment 3.2 covering `SE(2)` matrices `T01`, `T12`, `T02`, extracting `(X, Y, orientation)` from `T02`, validating against direct trigonometry with `np.allclose()`, and testing configurations `A`–`E`.
  - `assignment_3_3_inverse_kinematics.py` — Assignment 3.3 covering analytical 2-link IK, `FK -> IK` loop verification, multi-target reachability tests (`A`–`E`), and elbow-up vs. elbow-down comparisons.
  - `assignment_3_4_differential_kinematics.py` — Assignment 3.4 covering `jacobian_2link`, end-effector velocity $\dot{\mathbf{p}} = J\dot{\mathbf{q}}$, numerical finite-difference validation (`eps = 1e-5`), and singularity checks at $\theta_2 \in \{0^\circ, 45^\circ, 90^\circ, 180^\circ\}$.
  - `assignment_3_5_differential_drive.py` — Assignment 3.5 covering differential-drive FK, IK, round-trip validation with `np.allclose()`, world-frame velocities at `0°, 45°, 90°, 180°`, and wheel angular rate conversion.
  - `assignment_3_6_motion_integration_odometry.py` — Assignment 3.6 covering Euler pose integration, `dt=0.1` vs. `dt=0.01` trajectory comparisons, Matplotlib `X`–`Y` plotting (`trajectories.png`), encoder-increment `odometry_update`, and square-path drift experiments.

## Running the Examples

Requires Python and `numpy`:

```bash
python3 examples/robot_dof.py
python3 examples/planar_forward_kinematics.py
python3 examples/planar_inverse_kinematics.py
python3 examples/jacobian_2link.py
python3 examples/differential_drive.py
python3 examples/differential_drive_simulation.py
python3 assignments/assignment_3_1_robot_anatomy.py
python3 assignments/assignment_3_2_transformation_fk.py
python3 assignments/assignment_3_3_inverse_kinematics.py
python3 assignments/assignment_3_4_differential_kinematics.py
python3 assignments/assignment_3_5_differential_drive.py
python3 assignments/assignment_3_6_motion_integration_odometry.py
```
