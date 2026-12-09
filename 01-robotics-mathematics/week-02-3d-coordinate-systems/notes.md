# 3D Coordinate Systems Notes

## 1. 3D Coordinates in Robotics

In 3D space, a point in a coordinate frame is represented as a 3-element vector:

$$
p = \begin{bmatrix} x \\ y \\ z \end{bmatrix}
$$

For example, an object at `(3, 2, 1)` in the robot frame sits `3 m` along $x$, `2 m` along $y$, and `1 m` along $z$ relative to the robot origin.

## 2. Camera-to-Robot Transformation (Identical Orientation)

In general, transforming a 3D point from the camera frame to the robot frame uses a $3 \times 3$ rotation matrix ${}^R R_C$ and translation vector ${}^R t_C$:

$$
p_{\text{robot}} = {}^R R_C \, p_{\text{camera}} + {}^R t_C
$$

When the camera and robot share **identical orientations**, there is no rotation between frames, so ${}^R R_C = I_3$ (the $3 \times 3$ identity matrix):

$$
p_{\text{robot}} = I_3 \, p_{\text{camera}} + {}^R t_C = p_{\text{camera}} + {}^R t_C
$$

### Worked Calculation (`coordinate_frames_3d.py`)
- Camera position relative to robot: ${}^R t_C = [0.2, 0.0, 0.5]^T$
- Object position in camera frame: $p_{\text{camera}} = [1.0, 0.0, 0.0]^T$

$$
p_{\text{robot}} = \begin{bmatrix} 1 & 0 & 0 \\ 0 & 1 & 0 \\ 0 & 0 & 1 \end{bmatrix} \begin{bmatrix} 1.0 \\ 0.0 \\ 0.0 \end{bmatrix} + \begin{bmatrix} 0.2 \\ 0.0 \\ 0.5 \end{bmatrix} = \begin{bmatrix} 1.2 \\ 0.0 \\ 0.5 \end{bmatrix}
$$

## 3. Elementary 3D Rotation Matrices (`SO(3)`)

Rotating by angle $\theta$ around each principal axis:

$$
R_x(\theta) = \begin{bmatrix} 1 & 0 & 0 \\ 0 & \cos\theta & -\sin\theta \\ 0 & \sin\theta & \cos\theta \end{bmatrix}, \quad
R_y(\theta) = \begin{bmatrix} \cos\theta & 0 & \sin\theta \\ 0 & 1 & 0 \\ -\sin\theta & 0 & \cos\theta \end{bmatrix}, \quad
R_z(\theta) = \begin{bmatrix} \cos\theta & -\sin\theta & 0 \\ \sin\theta & \cos\theta & 0 \\ 0 & 0 & 1 \end{bmatrix}
$$

Every valid 3D rotation matrix belongs to $SO(3)$ and satisfies:
- **Orthogonality**: $R^T R = I_3$ (so $R^{-1} = R^T$)
- **Unit determinant**: $\det(R) = +1$

*(Note: In floating-point arithmetic, values such as `6.123234e-17` represent `0`.)*

### 90° Rotation Results for `[1, 0, 0]` (`rotation_matrices_3d.py`)

| Axis & Angle | Expected output |
|---|---|
| X, 90° | `[1, 0, 0]` |
| Y, 90° | `[0, 0, -1]` |
| Z, 90° | `[0, 1, 0]` |

## 4. Composing 3D Rotations (`assignment_2_2_rotation_matrices.py`)

Multiplying elementary rotation matrices composes sequential rotations (non-commutative in 3D, so order matters):

$$
R = R_z(90^\circ) \, R_y(45^\circ) \, R_x(30^\circ)
$$

Because $SO(3)$ is closed under matrix multiplication, the combined matrix $R$ also satisfies $\det(R) = 1$ and $R^T R = I_3$.
