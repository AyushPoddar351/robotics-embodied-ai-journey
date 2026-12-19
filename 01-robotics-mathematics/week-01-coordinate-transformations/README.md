# Week 01 — 2D Coordinate Transformations

Transforming a 2D point from a robot's local reference frame into the world frame using NumPy—both via separate rotation + translation and via a 3×3 homogeneous transformation matrix (`SE(2)`).

## Topics Covered

- World frame vs. robot local frame
- Converting orientation from degrees to radians (`np.radians`)
- 2D rotation matrix `R(θ)` in `SO(2)`
- Rigid-body 2D transformation: `object_world = R @ object_robot + robot_position`
- 2D homogeneous transformation matrix `T` in `SE(2)`: `object_world = T @ object_robot`
- Sweeping robot heading across `0°`, `90°`, `180°`, and `270°`

## Folder Structure

- `README.md` — Week 01 overview and usage instructions.
- `notes.md` — Mathematical notes and worked examples matching the scripts.
- `examples/`
  - `coordinate_transform.py` — Transforms an object's position from robot coordinates (`[1.0, 0.0]`) to world coordinates using `R @ object_robot + robot_position`.
  - `homogeneous_transform.py` — Performs the same transformation using a 3×3 `SE(2)` homogeneous transformation matrix `T` and homogeneous coordinates (`[1.0, 0.0, 1.0]`).
- `assignments/`
  - `bonus_orientation.py` — Bonus assignment script computing the object's world position automatically for orientations `0°`, `90°`, `180°`, and `270°`.

## Running the Examples

Requires Python and `numpy`:

```bash
python3 examples/coordinate_transform.py
python3 examples/homogeneous_transform.py
python3 assignments/bonus_orientation.py
```
