import numpy as np


def rotation_z(angle_deg):
    theta = np.radians(angle_deg)
    c, s = np.cos(theta), np.sin(theta)

    return np.array([
        [c, -s, 0.0],
        [s,  c, 0.0],
        [0.0, 0.0, 1.0]
    ])


def create_transform(R, t):
    T = np.eye(4)
    T[:3, :3] = R
    T[:3, 3] = t
    return T


def main():
    # Robot base pose in world
    R_WB = rotation_z(90)
    t_WB = np.array([5.0, 2.0, 0.0])

    T_WB = create_transform(R_WB, t_WB)

    # Camera pose relative to robot base
    R_BC = np.eye(3)
    t_BC = np.array([0.2, 0.0, 0.5])

    T_BC = create_transform(R_BC, t_BC)

    # Object detected in camera coordinates
    p_C = np.array([1.0, 0.0, 0.5, 1.0])

    # Transform camera -> robot -> world
    p_B = T_BC @ p_C
    p_W_sequential = T_WB @ p_B

    # Combine transformations
    T_WC = T_WB @ T_BC
    p_W_combined = T_WC @ p_C

    print("Object in camera frame:")
    print(p_C[:3])

    print("\nObject in robot frame:")
    print(np.round(p_B[:3], 6))

    print("\nObject in world frame (sequential):")
    print(np.round(p_W_sequential[:3], 6))

    print("\nObject in world frame (combined):")
    print(np.round(p_W_combined[:3], 6))

    # Verify both methods agree
    print("\nSequential and combined results match:")
    print(np.allclose(p_W_sequential, p_W_combined))


if __name__ == "__main__":
    main()
