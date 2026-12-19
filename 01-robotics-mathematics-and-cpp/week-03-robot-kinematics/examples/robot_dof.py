import numpy as np


class RobotArm:
    def __init__(self, joint_types):
        self.joint_types = joint_types
        self.dof = len(joint_types)

    def display_info(self):
        print("Robot Arm Information")
        print("---------------------")
        print(f"Number of joints: {self.dof}")
        print(f"Degrees of freedom: {self.dof}")

        for i, joint in enumerate(self.joint_types):
            print(f"Joint {i + 1}: {joint}")

    def set_configuration(self, values):
        if len(values) != self.dof:
            raise ValueError("Incorrect number of joint values")

        self.configuration = np.array(values, dtype=float)

    def display_configuration(self):
        print("\nCurrent Configuration:")

        for i, value in enumerate(self.configuration):
            print(f"Joint {i + 1}: {value}")


# Create a robot with three revolute joints
robot = RobotArm(["Revolute", "Revolute", "Revolute"])

robot.display_info()

# Set joint angles in degrees
robot.set_configuration([30, 45, -20])

robot.display_configuration()
