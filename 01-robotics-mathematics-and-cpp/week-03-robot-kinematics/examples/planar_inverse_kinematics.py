import numpy as np


def inverse_kinematics_2link(x, y, L1, L2):
    r = np.sqrt(x**2 + y**2)

    # Check whether the target is reachable
    if r > L1 + L2 or r < abs(L1 - L2):
        return None

    D = (x**2 + y**2 - L1**2 - L2**2) / (2 * L1 * L2)
    D = np.clip(D, -1.0, 1.0)

    # Elbow-down solution
    theta2 = np.arccos(D)

    beta = np.arctan2(
        L2 * np.sin(theta2),
        L1 + L2 * np.cos(theta2)
    )

    alpha = np.arctan2(y, x)

    theta1 = alpha - beta

    return np.degrees(theta1), np.degrees(theta2)


result = inverse_kinematics_2link(
    x=2.1203,
    y=2.4489,
    L1=2.0,
    L2=1.5
)

print(result)
