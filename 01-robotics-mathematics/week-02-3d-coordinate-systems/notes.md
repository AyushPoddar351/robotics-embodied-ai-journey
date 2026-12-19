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

## 5. 3D Homogeneous Transformations (`SE(3)`, `homogeneous_transform_3d.py`)

Combining a 3D rotation $R \in SO(3)$ and translation $t = [t_x, t_y, t_z]^T \in \mathbb{R}^3$ gives a $4 \times 4$ matrix in $SE(3)$:

$$
T = \begin{bmatrix} R & t \\ 0^T & 1 \end{bmatrix}
$$

Representing a 3D point in homogeneous coordinates $p_{\text{camera}} = [x, y, z, 1]^T$, the robot-frame coordinates are obtained with a single matrix multiplication:

$$
p_{\text{robot}} = T \, p_{\text{camera}}
$$

### Worked Example (`homogeneous_transform_3d.py`)
- Camera translation relative to robot: $t = [2.0, 3.0, 1.0]^T$
- Camera rotation relative to robot: $R = R_z(90^\circ)$
- Point in camera frame: $[1.0, 0.0, 0.0]^T$

$$
T = \begin{bmatrix} 0 & -1 & 0 & 2.0 \\ 1 & 0 & 0 & 3.0 \\ 0 & 0 & 1 & 1.0 \\ 0 & 0 & 0 & 1 \end{bmatrix}, \qquad
T \begin{bmatrix} 1.0 \\ 0.0 \\ 0.0 \\ 1.0 \end{bmatrix} = \begin{bmatrix} 2.0 \\ 4.0 \\ 1.0 \\ 1.0 \end{bmatrix}
$$

Resulting point in robot frame: `[2.0, 4.0, 1.0]`.

## 6. Composing Homogeneous Transformations (`assignment_2_3_homogeneous_transform.py`)

Sequential `SE(3)` transforms compose via matrix multiplication. For $T_{\text{combined}} = T_1 T_2$, $T_2$ is applied to the point first, followed by $T_1$:

$$
T_{\text{combined}} \, p = (T_1 T_2) \, p = T_1 (T_2 \, p)
$$

Every valid 4×4 homogeneous matrix preserves the bottom row $[0, 0, 0, 1]$, including any composition $T_1 T_2$. With $T_1 = (R_z(90^\circ), [2, 3, 1])$, $T_2 = (R_x(90^\circ), [0, 1, 0])$, and $p = [1, 0, 0]^T$:
- $T_1 \, p_h \to [2, 4, 1]$
- $(T_1 T_2) \, p_h \to [1, 4, 1]$

## 7. Inverse Homogeneous Transformation (`inverse_transform_3d.py`)

Because a rigid-body transform $T \in SE(3)$ consists of an orthogonal rotation $R \in SO(3)$ ($R^{-1} = R^T$) and translation $t$, its exact inverse can be computed analytically without general matrix inversion:

$$
T = \begin{bmatrix} R & t \\ 0^T & 1 \end{bmatrix} \quad \Longrightarrow \quad
T^{-1} = \begin{bmatrix} R^T & -R^T t \\ 0^T & 1 \end{bmatrix}
$$

Note that the inverse translation is $-R^T t$ (not $-t$), because the translation must also be expressed in the rotated frame.

### Round-Trip Verification (`inverse_transform_3d.py`)
- Camera pose: $R = R_z(90^\circ)$, $t = [2.0, 3.0, 1.0]^T$
- Camera-to-robot: $T \, [1.0, 0.0, 0.0, 1.0]^T \to [2.0, 4.0, 1.0, 1.0]^T$
- Robot-to-camera: $T^{-1} \, [2.0, 4.0, 1.0, 1.0]^T \to [1.0, 0.0, 0.0, 1.0]^T$
- Identity checks: $T \, T^{-1} = I_4$ and $T^{-1} \, T = I_4$ (`np.allclose(..., np.eye(4))` is `True`)

### Assignment 2.4 (`assignment_2_4_inverse_transform.py`)
- Transformation: $R = R_y(90^\circ)$, $t = [1, 2, 3]^T$
- Forward: $T \, [2, 1, 4, 1]^T \to [5, 3, 1, 1]^T$
- Inverse recovery: $T^{-1} \, [5, 3, 1, 1]^T \to [2, 1, 4, 1]^T$ (`np.allclose` verified)
- Identity checks: $T \, T^{-1} = I_4$ and $T^{-1} \, T = I_4$ (`True`)

## 8. Euler Angles: Roll, Pitch, Yaw (`euler_angles.py`)

3D orientation is often parameterized with three Euler angles:
- **Roll** ($\phi$): rotation around X
- **Pitch** ($\theta$): rotation around Y
- **Yaw** ($\psi$): rotation around Z

Using the **Z-Y-X convention** (roll around X acts first, then pitch around Y, then yaw around Z):

$$
R = R_z(\psi) \, R_y(\theta) \, R_x(\phi)
$$

Because each factor is in $SO(3)$, the resulting matrix satisfies $\det(R) = 1$ and $R^T R = I_3$ (demonstrated with $\text{roll}=30^\circ, \text{pitch}=45^\circ, \text{yaw}=60^\circ$).

### Non-Commutativity & Gimbal Lock (`assignment_2_5_euler_angles.py`)
- **Order matters**: $R_z(90^\circ) R_x(90^\circ) [1, 0, 0]^T = [0, 1, 0]^T$, whereas $R_x(90^\circ) R_z(90^\circ) [1, 0, 0]^T = [0, 0, 1]^T$.
- **Gimbal lock singularity at $\text{pitch} = \pm 90^\circ$**: $\cos(\text{pitch}) \to 0$ and the X (roll) axis aligns with the Z (yaw) axis. One degree of freedom collapses—infinitely many $(\text{roll}, \text{yaw})$ pairs sharing the same $(\text{roll} - \text{yaw})$ yield the identical rotation matrix, and near $90^\circ$ ($89^\circ, 91^\circ$) small orientation perturbations cause large instabilities in extracted roll/yaw angles.

## 9. Transformation Chains (`transformation_chain.py`)

Multi-frame robotic pipelines chain rigid-body transforms from sensor → robot base → world:

$$
{}^W T_C = {}^W T_B \, {}^B T_C
$$

Applying the transforms sequentially gives the exact same result as multiplying the combined matrix once:

$$
p_W = {}^W T_B ({}^B T_C \, p_C) = ({}^W T_B \, {}^B T_C) \, p_C = {}^W T_C \, p_C
$$

With ${}^W T_B = (R_z(90^\circ), [5.0, 2.0, 0.0])$, ${}^B T_C = (I_3, [0.2, 0.0, 0.5])$, and $p_C = [1.0, 0.0, 0.5]^T$:
- Robot base frame: $p_B = [1.2, 0.0, 1.0]^T$
- World frame (both sequential and combined): $p_W = [5.0, 3.2, 1.0]^T$

### Assignment 2.6 (`assignment_2_6_transformation_chain.py`)
- Robot in world: `t = [4, 3, 0]`, `yaw = 45°`; Camera in robot: `t = [0.3, 0, 0.6]`, `pitch = 15°`.
- Both sequential (${}^W T_B ({}^B T_C \, p_C)$) and combined (${}^W T_C \, p_C$) agree via `np.allclose()`.
- Applying $T_{WC}^{-1}$ recovers the exact camera-frame point $p_C = [2, 0.5, 1, 1]^T$.
