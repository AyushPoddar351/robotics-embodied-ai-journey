# 2D Coordinate Transformations Notes

## 1. Robot Frame vs. World Frame

In 2D mobile robotics, we commonly distinguish between two frames:
- **World frame**: a fixed global coordinate system.
- **Robot frame**: attached to the robot, moving and rotating with it.

An object detected by the robot's sensors is measured in the **robot frame** (`object_robot`), and must be converted into the **world frame** (`object_world`) for mapping or navigation.

## 2. 2D Rotation Matrix (`SO(2)`)

Given a robot heading angle $\theta$ (converted from degrees to radians via $\theta_{\text{rad}} = \text{radians}(\theta_{\text{deg}})$), the 2D rotation matrix is:

$$
R(\theta) = \begin{bmatrix} \cos\theta & -\sin\theta \\ \sin\theta & \cos\theta \end{bmatrix}
$$

Key properties:
- **Orthogonal**: $R^T R = I$, $\det(R) = 1$.
- Rotating a local vector $p_{\text{robot}}$ aligns it with the world axes via matrix-vector multiplication $R \, p_{\text{robot}}$.

## 3. Rotation + Translation (`coordinate_transform.py`)

To express a point from the robot frame in the world frame, rotate it into the world orientation and add the robot's world position $t = [x, y]^T$:

$$
p_{\text{world}} = R(\theta) \, p_{\text{robot}} + t
$$

In NumPy (`@` is matrix multiplication):

```python
object_world = R @ object_robot + robot_position
```

## 4. Homogeneous Transformation Matrix (`SE(2)`, `homogeneous_transform.py`)

Instead of applying rotation and translation as two separate operations, we can combine $R(\theta)$ and $t = [x, y]^T$ into a single 3×3 homogeneous transformation matrix:

$$
T = \begin{bmatrix} \cos\theta & -\sin\theta & x \\ \sin\theta & \cos\theta & y \\ 0 & 0 & 1 \end{bmatrix}
$$

Using homogeneous coordinates $p_{\text{robot}} = [p_x, p_y, 1]^T$:

$$
p_{\text{world}} = T \, p_{\text{robot}} = \begin{bmatrix} R & t \\ 0^T & 1 \end{bmatrix} \begin{bmatrix} p_x \\ p_y \\ 1 \end{bmatrix} = \begin{bmatrix} R \, [p_x, p_y]^T + t \\ 1 \end{bmatrix}
$$

Slicing `object_world[:2]` recovers the 2D Cartesian coordinates.

## 5. Worked Example & Orientation Sweep (`bonus_orientation.py`)

For robot position $(x, y) = (2.0, 3.0)$ and object at $[1.0, 0.0]^T$ in the robot frame:

| Robot orientation | $R(\theta)\,[1, 0]^T$ | World position |
|---|---|---|
| $0^\circ$ | $(1, 0)$ | $(3, 3)$ |
| $90^\circ$ | $(0, 1)$ | $(2, 4)$ |
| $180^\circ$ | $(-1, 0)$ | $(1, 3)$ |
| $270^\circ$ | $(0, -1)$ | $(2, 2)$ |
