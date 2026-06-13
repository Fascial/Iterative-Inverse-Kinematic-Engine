import os
import math
import time
import random
import ctypes

clibrary = ctypes.CDLL(os.path.join(os.path.dirname(__file__), "clibrary.so"))


class Robotic_Arm:
    def __init__(
        self,
        link_lens: list[float],
        end_effector_pos: list[float] = None,
        constraints: list[float] = None,
    ):
        self.link_lens = link_lens
        self.link_num = len(link_lens)
        if constraints is None:
            self.constraints = [[0, 180] for _ in link_lens]
        else:
            self.constraints = constraints
        self.end_effector_pos = end_effector_pos
        self.c_links = (ctypes.c_double * self.link_num)()

    def calculate_pos(self, angles: list[float]) -> list[float]:
        pos = [0, 0]
        for i, angle in enumerate(angles):
            pos[0] += self.link_lens[i] * math.cos(angle)
            pos[1] += self.link_lens[i] * math.sin(angle)
        return pos

    def get_link_pos(self, angles: list[float]) -> list[list[float]]:
        joint_positions = [[0, 0]]
        x, y = 0, 0
        for i, angle in enumerate(angles):
            x += self.link_lens[i] * math.cos(angle)
            y += self.link_lens[i] * math.sin(angle)
            joint_positions.append([x, y])
        return joint_positions

    def get_joint_angles(self, angles: list[float]) -> list[float]:
        joint_angles: list[float] = [angles[0]]

        for i in range(len(angles) - 1):
            angles1 = angles[i]
            angles2 = angles[i + 1]
            joint_angles.append(math.pi - (angles2 - angles1))
        return joint_angles

    def get_x_relative_angles(self, joint_angles: list[float]) -> list[float]:
        angles = []
        angle_sum = 0
        for i, joint_angle in enumerate(joint_angles):
            angle_sum += joint_angle
            angle = angle_sum - i * math.pi
            angles.append(angle)
        return angles

    def apply_constraints(self, angles: list[float]) -> list[float]:
        joint_angles = self.get_joint_angles(angles)
        for i, angle in enumerate(joint_angles):
            constraint = self.constraints[i]
            joint_angles[i] = min(max(angle, constraint[0]), constraint[1])
        angles = self.get_x_relative_angles(joint_angles)
        return angles

    def calculate_loss(
        self, guessed_angles: list[float], required_pos: list[float]
    ) -> float:
        guessed_pos = self.calculate_pos(guessed_angles)
        loss = (guessed_pos[0] - required_pos[0]) ** 2 + (
            guessed_pos[1] - required_pos[1]
        ) ** 2
        return loss

    def find_angles2(
        self,
        pos: list[float],
        iterations: int = 1000,
        lr: float = 0.5,
        prev_angles: list[float] = None,
    ):
        c_pos = (ctypes.c_double * 2)()
        c_pos[0], c_pos[1] = pos

        c_angles = (ctypes.c_double * self.link_num)()

        clibrary.find_angles(
            c_angles,
            self.c_links,
            c_pos,
            iterations,
            ctypes.c_double(lr),
            self.link_num,
        )

        angles = [c_angles[i] for i in range(self.link_num)]

        return angles

    def find_angles(
        self,
        pos: list[float],
        iterations: int = 1000,
        lr: float = 0.5,
        prev_angles: list[float] = None,
    ):
        # da = 0.0001
        if prev_angles:
            angles = prev_angles
        else:
            angles = [math.pi / 4 for _ in range(self.link_num)]
        for _ in range(iterations):
            guessx, guessy = self.calculate_pos(angles)
            for i in range(len(angles) - 1, -1, -1):
                angle = angles[i]
                y_portion = (guessy - pos[1]) * math.cos(angle)
                x_portion = (guessx - pos[0]) * math.sin(angle)
                neg_slope = 2 * self.link_lens[i] * (x_portion - y_portion)
                
                new_angle = angle + lr * neg_slope
                angles[i] = new_angle
                
                guessx += self.link_lens[i] * (math.cos(new_angle) - math.cos(angle))
                guessy += self.link_lens[i] * (math.sin(new_angle) - math.sin(angle))
        return angles
        # return [math.degrees(angle) for angle in angles]


if __name__ == "__main__":
    link_lens = [0.5, 0.5, 0.5]
    position = [1, 0]
    # Creating a Robotic Arm object
    arm = Robotic_Arm(link_lens)
    angles = [random.uniform(0, math.pi / 2) for _ in range(3)]
    print([math.degrees(angle) for angle in angles])
    joint_angles = arm.get_joint_angles(angles)
    print([math.degrees(angle) for angle in joint_angles])

    print([math.degrees(angle) for angle in arm.get_x_relative_angles(joint_angles)])

    # Printing True Solution and required position
    print(f"Required Spatial Position: {position}")

    # Solve for angles to achieve required position
    start = time.perf_counter()
    # angles = arm.find_angles(position)
    angles = arm.find_angles2(position)
    print(f"Time Taken: {time.perf_counter() - start} secs")
    # Printing acquired solution, position and final loss
    print(f"Joint angle: {[angle for angle in angles]}")
    print(f"Acquired Position: {arm.calculate_pos(angles)}")
    print(f"Error: {math.sqrt(arm.calculate_loss(angles, position))}")
    print(arm.get_link_pos(angles))
