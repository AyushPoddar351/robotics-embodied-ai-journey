# Coordinate Transformations Notes

## 1. Why Reference Frames Matter

A robot reasons across multiple coordinate frames simultaneously:
- **World / Map frame**: fixed global reference.
- **Base frame (`base_link`)**: attached to the robot chassis.
- **Sensor frames (`camera_link`, `lidar_link`)**: mounted relative to the base.

To fuse sensor measurements or plan motion, points expressed in one frame must be transformed into another.

## 2. Rotation Matrices: `SO(2)` and `SO(3)`

A rotation matrix $R$ is orthogonal with determinant $+1$:

$$
R^T R = I, \qquad \det(R) = 1
$$

In 2D, rotating by angle $\theta$:

$$
R(\theta) = \begin{bmatrix} \cos\theta & -\sin\theta \\ \sin\theta & \cos\theta \end{bmatrix}
$$

Key property: $R^{-1} = R^T$.

## 3. Homogeneous Transformations: `SE(2)` and `SE(3)`

Combining rotation $R$ and translation $t$ into a single matrix multiplication uses homogeneous coordinates ($[x, y, 1]^T$ in 2D, $[x, y, z, 1]^T$ in 3D):

$$
T = \begin{bmatrix} R & t \\ 0^T & 1 \end{bmatrix}
$$

## 4. Frame Composition & Inversion

- **Composition**: if ${}^A T_B$ maps points from frame $B$ to frame $A$, and ${}^B T_C$ maps from $C$ to $B$, then:

  $${}^A T_C = {}^A T_B \, {}^B T_C$$

- **Analytical Inverse**: rather than running general matrix inversion, rigid-body transforms invert cleanly as:

  $$T^{-1} = \begin{bmatrix} R^T & -R^T t \\ 0^T & 1 \end{bmatrix}$$
