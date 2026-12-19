# Week 02 — 3D Coordinate Systems

Representing 3D points, transforming sensor measurements between camera and robot frames, constructing 3D rotation matrices (`SO(3)`), and composing 4×4 rigid-body transformations (`SE(3)`) using NumPy.

## Topics Covered

- 3D coordinate frames (`x, y, z`) in robotics
- Representing a 3D point in the robot frame (`[3.0, 2.0, 1.0]`)
- Camera-to-robot frame translation with identical orientation (`R = I_3`)
- Transforming a camera-frame point (`[1.0, 0.0, 0.0]`) into the robot frame (`[1.2, 0.0, 0.5]`)
- Elementary 3D rotation matrices around X, Y, and Z (`R_x`, `R_y`, `R_z`)
- Composing 3D rotations (`R = R_z(90°) R_y(45°) R_x(30°)`)
- Verifying `SO(3)` properties: $\det(R) = 1$ and orthogonality ($R^T R = I_3$)
- 4×4 `SE(3)` homogeneous transformation matrix (`create_transform`) mapping a camera-frame point into the robot frame
- Analytical `SE(3)` inverse (`inverse_transform`) mapping points back from robot frame to camera frame and verifying $T T^{-1} = T^{-1} T = I_4$

## Files

- `coordinate_frames_3d.py` — NumPy implementation of the 3D frame definitions and camera-to-robot point conversion.
- `rotation_matrices_3d.py` — Implements `rotation_x`, `rotation_y`, and `rotation_z`, tests 90° rotations on `[1.0, 0.0, 0.0]`, and verifies determinant and orthogonality.
- `assignment_2_2_rotation_matrices.py` — Standalone Assignment 2.2 script covering X/Y/Z 90° rotations, 180° Z rotation, combined rotation `R_z(90°) R_y(45°) R_x(30°)`, and `SO(3)` checks.
- `homogeneous_transform_3d.py` — Implements `rotation_z` and `create_transform` to build a 4×4 `SE(3)` matrix and transform a camera-frame point `[1.0, 0.0, 0.0]` into the robot frame (`[2.0, 4.0, 1.0]`).
- `assignment_2_3_homogeneous_transform.py` — Standalone Assignment 2.3 script implementing `rotation_x`/`y`/`z`, `create_transform`, `T1`, `T2`, `T_combined = T1 @ T2`, point transformations, and last-row `[0, 0, 0, 1]` checks.
- `inverse_transform_3d.py` — Implements `inverse_transform` using $T^{-1} = \begin{bmatrix} R^T & -R^T t \\ 0^T & 1 \end{bmatrix}$, recovers the camera-frame point `[1.0, 0.0, 0.0]` from the robot-frame point `[2.0, 4.0, 1.0]`, and verifies $T T^{-1} = I_4$ and $T^{-1} T = I_4$.
- `assignment_2_4_inverse_transform.py` — Standalone Assignment 2.4 script implementing `rotation_x`/`y`/`z`, `create_transform`, `inverse_transform`, transforming `[2, 1, 4]` with `(R_y(90°), [1, 2, 3])`, recovering it, and verifying $T T^{-1} = T^{-1} T = I_4$ via `np.allclose()`.
- `notes.md` — Mathematical notes and worked examples for 3D coordinate frames, `SO(3)` rotations, and `SE(3)` transforms.

## Running the Examples

Requires Python and `numpy`:

```bash
python3 coordinate_frames_3d.py
python3 rotation_matrices_3d.py
python3 assignment_2_2_rotation_matrices.py
python3 homogeneous_transform_3d.py
python3 assignment_2_3_homogeneous_transform.py
python3 inverse_transform_3d.py
python3 assignment_2_4_inverse_transform.py
```
