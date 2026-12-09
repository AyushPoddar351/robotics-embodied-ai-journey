import numpy as np

# 1. Initial coordinate-frame exercise: 3D object point in the robot frame
object_robot_initial = np.array([3.0, 2.0, 1.0])

# 2. Camera position relative to the robot frame
camera_in_robot = np.array([0.2, 0.0, 0.5])

# 3. Identical orientation between camera and robot frames (3x3 identity matrix)
R_robot_camera = np.eye(3)

# 4. Object coordinates in the camera frame -> transform to the robot frame
object_camera = np.array([1.0, 0.0, 0.0])
object_robot = R_robot_camera @ object_camera + camera_in_robot

print("Initial 3D object point in robot frame:")
print(object_robot_initial)

print("\nCamera position relative to robot:")
print(camera_in_robot)

print("\nObject position in camera frame:")
print(object_camera)

print("\nObject position in robot frame (camera-to-robot conversion):")
print(object_robot)
