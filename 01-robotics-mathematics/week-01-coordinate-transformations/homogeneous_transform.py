import numpy as np

# Robot pose in world coordinates
x = 2.0
y = 3.0
theta = np.radians(90)

# Construct homogeneous transformation matrix
T = np.array([
    [np.cos(theta), -np.sin(theta), x],
    [np.sin(theta),  np.cos(theta), y],
    [0.0,            0.0,           1.0]
])

# Object position relative to robot
object_robot = np.array([1.0, 0.0, 1.0])

# Transform into world coordinates
object_world = T @ object_robot

print("Homogeneous transformation matrix:")
print(T)

print("\nObject position in world coordinates:")
print(object_world)

print("\nFinal 2D position:")
print(object_world[:2])
