import numpy as np


def jacobian_2link(theta1_deg, theta2_deg, L1, L2):
    t1 = np.radians(theta1_deg)
    t2 = np.radians(theta2_deg)

    J = np.array([
        [
            -L1 * np.sin(t1) - L2 * np.sin(t1 + t2),
            -L2 * np.sin(t1 + t2)
        ],
        [
            L1 * np.cos(t1) + L2 * np.cos(t1 + t2),
            L2 * np.cos(t1 + t2)
        ]
    ])

    return J


J = jacobian_2link(30, 45, 2.0, 1.5)

joint_velocity = np.array([0.1, 0.2])

end_effector_velocity = J @ joint_velocity

print("Jacobian:")
print(J)

print("End-effector velocity:")
print(end_effector_velocity)

print("Determinant:")
print(np.linalg.det(J))
