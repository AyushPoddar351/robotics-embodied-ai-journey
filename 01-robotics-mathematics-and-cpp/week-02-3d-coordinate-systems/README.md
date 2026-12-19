# Week 02 — 3D Coordinate Systems

Representing 3D points, transforming sensor measurements between camera and robot frames, constructing 3D rotation matrices (`SO(3)`), composing/inverting 4×4 rigid-body transformations (`SE(3)`), and converting Euler angles (roll, pitch, yaw) using NumPy.

## Topics Covered

- 3D coordinate frames (`x, y, z`) in robotics
- Camera-to-robot frame translation with identical orientation (`R = I_3`)
- Elementary 3D rotation matrices around X, Y, and Z (`R_x`, `R_y`, `R_z`)
- Composing 3D rotations and verifying `SO(3)` properties ($\det(R) = 1$, $R^T R = I_3$)
- 4×4 `SE(3)` homogeneous transformation matrices (`create_transform`) and composition
- Analytical `SE(3)` inverse (`inverse_transform`) and identity verification ($T T^{-1} = T^{-1} T = I_4$)
- Euler angles (roll, pitch, yaw) to rotation matrix conversion using Z-Y-X convention and gimbal lock singularity near $\text{pitch} = \pm 90^\circ$
- Transformation chains across multiple frames (`world <- robot base <- camera`) comparing sequential vs. combined `SE(3)` multiplication

## Folder Structure

- `README.md` — Week 02 overview and usage instructions.
- `notes.md` — Mathematical notes and worked examples for 3D coordinate frames, `SO(3)` rotations, `SE(3)` transforms, and Euler angles.
- `examples/`
  - `coordinate_frames_3d.py` — 3D frame definitions and camera-to-robot point conversion (`[1.0, 0.0, 0.0]` → `[1.2, 0.0, 0.5]`).
  - `rotation_matrices_3d.py` — Implements `rotation_x`, `rotation_y`, and `rotation_z`, tests 90° rotations on `[1.0, 0.0, 0.0]`, and verifies determinant and orthogonality.
  - `homogeneous_transform_3d.py` — Implements `rotation_z` and `create_transform` to build a 4×4 `SE(3)` matrix and transform `[1.0, 0.0, 0.0]` into the robot frame (`[2.0, 4.0, 1.0]`).
  - `inverse_transform_3d.py` — Implements `inverse_transform`, recovers `[1.0, 0.0, 0.0]` from `[2.0, 4.0, 1.0]`, and verifies $T T^{-1} = T^{-1} T = I_4$.
  - `euler_angles.py` — Converts roll, pitch, and yaw angles into a 3×3 `SO(3)` rotation matrix using the Z-Y-X convention (`Rz @ Ry @ Rx`).
  - `transformation_chain.py` — Chains `T_WB` and `T_BC` (`T_WC = T_WB @ T_BC`) to transform a camera-frame object `[1.0, 0.0, 0.5]` through `robot` into `world` and verifies sequential vs. combined equivalence.
- `assignments/`
  - `assignment_2_2_rotation_matrices.py` — Assignment 2.2: X/Y/Z 90° rotations, 180° Z rotation, combined `R_z(90°) R_y(45°) R_x(30°)`, and `SO(3)` checks.
  - `assignment_2_3_homogeneous_transform.py` — Assignment 2.3: `T1`, `T2`, `T_combined = T1 @ T2`, point transformations, and last-row `[0, 0, 0, 1]` checks.
  - `assignment_2_4_inverse_transform.py` — Assignment 2.4: `(R_y(90°), [1, 2, 3])` forward/inverse point recovery on `[2, 1, 4]` and `np.allclose()` checks.
  - `assignment_2_5_euler_angles.py` — Assignment 2.5: Z-Y-X Euler conversion (`30°, 45°, 60°`), non-commutativity (`Rz(90) Rx(90)` vs `Rx(90) Rz(90)`), and gimbal lock across pitch `0°`–`180°`.
  - `assignment_2_6_transformation_chain.py` — Assignment 2.6: Full `world <- robot <- camera` chain with Euler poses (`yaw=45°`, `pitch=15°`), sequential vs. combined verification, and $T_{WC}^{-1}$ point recovery.

## Running the Examples

Requires Python and `numpy`:

```bash
python3 examples/coordinate_frames_3d.py
python3 examples/rotation_matrices_3d.py
python3 examples/homogeneous_transform_3d.py
python3 examples/inverse_transform_3d.py
python3 examples/euler_angles.py
python3 examples/transformation_chain.py

python3 assignments/assignment_2_2_rotation_matrices.py
python3 assignments/assignment_2_3_homogeneous_transform.py
python3 assignments/assignment_2_4_inverse_transform.py
python3 assignments/assignment_2_5_euler_angles.py
python3 assignments/assignment_2_6_transformation_chain.py
```
