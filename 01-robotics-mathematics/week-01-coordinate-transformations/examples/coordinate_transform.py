
import numpy as np

# 1. Robot position in the world
robot_position = np.array([2.0, 3.0])

# 2. Robot orientation in degrees
theta_degrees = 90

# Convert degrees to radians
theta = np.radians(theta_degrees)

# 3. Construct the rotation matrix
R = np.array([
    [np.cos(theta), -np.sin(theta)],
    [np.sin(theta),  np.cos(theta)]
])

# 4. Object position relative to the robot
object_robot = np.array([1.0, 0.0])

# 5. Transform object position into world coordinates
object_world = R @ object_robot + robot_position

# Display results
print("Rotation matrix:")
print(R)

print("\nObject position relative to robot:")
print(object_robot)

print("\nObject position in world:")
print(object_world)
