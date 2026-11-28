"""Week 01: 2D and 3D coordinate transformations for robotics."""

from __future__ import annotations

import math
from typing import Iterable, Sequence

Matrix = list[list[float]]
Vector = list[float]


def rotation_2d(theta_rad: float) -> Matrix:
    """Return the 2x2 rotation matrix in SO(2) for angle theta_rad."""
    c = math.cos(theta_rad)
    s = math.sin(theta_rad)
    return [
        [c, -s],
        [s, c],
    ]


def transform_2d(x: float, y: float, theta_rad: float) -> Matrix:
    """Return the 3x3 homogeneous transformation matrix in SE(2)."""
    r = rotation_2d(theta_rad)
    return [
        [r[0][0], r[0][1], x],
        [r[1][0], r[1][1], y],
        [0.0, 0.0, 1.0],
    ]


def rotation_z_3d(theta_rad: float) -> Matrix:
    """Return the 3x3 rotation matrix around the Z axis in SO(3)."""
    c = math.cos(theta_rad)
    s = math.sin(theta_rad)
    return [
        [c, -s, 0.0],
        [s, c, 0.0],
        [0.0, 0.0, 1.0],
    ]


def transform_3d(rotation: Matrix, translation: Sequence[float]) -> Matrix:
    """Return the 4x4 homogeneous transformation matrix in SE(3)."""
    if len(rotation) != 3 or any(len(row) != 3 for row in rotation):
        raise ValueError("rotation must be a 3x3 matrix")
    if len(translation) != 3:
        raise ValueError("translation must be a 3-element vector")

    tx, ty, tz = (float(v) for v in translation)
    return [
        [rotation[0][0], rotation[0][1], rotation[0][2], tx],
        [rotation[1][0], rotation[1][1], rotation[1][2], ty],
        [rotation[2][0], rotation[2][1], rotation[2][2], tz],
        [0.0, 0.0, 0.0, 1.0],
    ]


def matmul(a: Matrix, b: Matrix) -> Matrix:
    """Multiply two compatible matrices a and b."""
    if not a or not b or len(a[0]) != len(b):
        raise ValueError("Incompatible matrix dimensions for multiplication")
    rows, inner, cols = len(a), len(b), len(b[0])
    return [
        [sum(a[i][k] * b[k][j] for k in range(inner)) for j in range(cols)]
        for i in range(rows)
    ]


def transform_point(matrix: Matrix, point: Iterable[float]) -> Vector:
    """Apply a homogeneous transformation matrix to a 2D or 3D point."""
    coords = [float(v) for v in point]
    dim = len(matrix) - 1
    if len(matrix) != len(matrix[0]) or len(coords) != dim:
        raise ValueError(f"Expected a {dim}D point for a {len(matrix)}x{len(matrix)} matrix")

    homog = coords + [1.0]
    transformed = [
        sum(matrix[row][col] * homog[col] for col in range(len(homog)))
        for row in range(len(matrix))
    ]
    return transformed[:dim]


def invert_se_matrix(matrix: Matrix) -> Matrix:
    """Invert an SE(2) or SE(3) homogeneous transformation matrix analytically."""
    dim = len(matrix) - 1
    if len(matrix) != len(matrix[0]) or dim not in (2, 3):
        raise ValueError("Expected a 3x3 (SE(2)) or 4x4 (SE(3)) matrix")

    r_t = [[matrix[col][row] for col in range(dim)] for row in range(dim)]
    t = [matrix[row][dim] for row in range(dim)]
    t_inv = [-sum(r_t[row][col] * t[col] for col in range(dim)) for row in range(dim)]

    result = [r_t[row] + [t_inv[row]] for row in range(dim)]
    result.append([0.0] * dim + [1.0])
    return result


def main() -> None:
    """Demonstrate 2D and 3D frame composition and point transformations."""
    # Robot base pose in world frame: (x=2.0, y=1.0, yaw=90 deg)
    t_world_base = transform_2d(2.0, 1.0, math.pi / 2)
    # Sensor mounted on robot base: (x=0.5, y=0.0, yaw=0 deg)
    t_base_sensor = transform_2d(0.5, 0.0, 0.0)

    t_world_sensor = matmul(t_world_base, t_base_sensor)
    p_sensor = [1.0, 0.0]
    p_world = transform_point(t_world_sensor, p_sensor)

    t_sensor_world = invert_se_matrix(t_world_sensor)
    p_recovered = transform_point(t_sensor_world, p_world)

    print("2D point in sensor frame:", p_sensor)
    print("2D point in world frame :", [round(v, 4) for v in p_world])
    print("2D recovered in sensor  :", [round(v, 4) for v in p_recovered])

    # 3D example: Z-axis rotation + translation
    t_world_cam = transform_3d(rotation_z_3d(math.pi / 2), [1.0, 2.0, 0.5])
    p_cam_3d = [1.0, 0.0, 0.2]
    p_world_3d = transform_point(t_world_cam, p_cam_3d)
    print("3D point in world frame :", [round(v, 4) for v in p_world_3d])


if __name__ == "__main__":
    main()
