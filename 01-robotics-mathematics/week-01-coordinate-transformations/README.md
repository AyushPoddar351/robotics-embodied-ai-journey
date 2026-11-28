# Week 01 — Coordinate Transformations

Foundational 2D (`SE(2)`) and 3D (`SE(3)`) rigid-body coordinate transformations for robotics.

## Topics Covered

- Reference frames and rigid-body poses
- 2D and 3D rotation matrices (`SO(2)`, `SO(3)`)
- Homogeneous transformation matrices (`SE(2)`, `SE(3)`)
- Chaining transforms across frame trees (`T_world_sensor = T_world_base @ T_base_sensor`)
- Analytical inversion of rigid-body transforms

## Files

- `coordinate_transform.py` — Pure-Python reference implementation and worked 2D/3D examples.
- `notes.md` — Mathematical notes and intuition for coordinate frames and transformations.

## Running the Example

```bash
python coordinate_transform.py
```
