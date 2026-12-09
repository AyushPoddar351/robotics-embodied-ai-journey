# Week 02 — 3D Coordinate Systems

Representing 3D points and transforming sensor measurements between a camera frame and a robot frame using NumPy.

## Topics Covered

- 3D coordinate frames (`x, y, z`) in robotics
- Representing a 3D point in the robot frame (`[3.0, 2.0, 1.0]`)
- Camera-to-robot frame translation with identical orientation (`R = I_3`)
- Transforming a camera-frame point (`[1.0, 0.0, 0.0]`) into the robot frame (`[1.2, 0.0, 0.5]`)

## Files

- `coordinate_frames_3d.py` — NumPy implementation of the 3D frame definitions and camera-to-robot point conversion.
- `notes.md` — Notes and worked math for 3D coordinate frames and pure-translation frame shifts.

## Running the Example

Requires Python and `numpy`:

```bash
python3 coordinate_frames_3d.py
```
