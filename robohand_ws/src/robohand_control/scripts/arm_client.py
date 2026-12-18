#!/usr/bin/env python3
"""Move the RoboHand arm to a joint-space pose.

Usage:
    ros2 run robohand_control arm_client.py 0.0 0.5 -0.5
    #         (shoulder_pan  shoulder_lift  elbow)  in radians
"""

import argparse
import sys

import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from control_msgs.action import FollowJointTrajectory
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

JOINTS = ['shoulder_pan_joint', 'shoulder_lift_joint', 'elbow_joint']


class ArmClient(Node):
    def __init__(self):
        super().__init__('arm_client')
        self._client = ActionClient(
            self, FollowJointTrajectory, '/arm_controller/follow_joint_trajectory'
        )

    def move(self, positions) -> bool:
        if not self._client.wait_for_server(timeout_sec=10.0):
            self.get_logger().error('Arm action server not available')
            return False

        goal = FollowJointTrajectory.Goal()
        trajectory = JointTrajectory()
        trajectory.joint_names = JOINTS
        point = JointTrajectoryPoint()
        point.positions = [float(p) for p in positions]
        point.velocities = [0.0] * len(JOINTS)
        point.time_from_start.sec = 3
        point.time_from_start.nanosec = 0
        trajectory.points.append(point)
        goal.trajectory = trajectory

        self.get_logger().info(f'Sending arm goal: {point.positions}')
        future = self._client.send_goal_async(goal)
        rclpy.spin_until_future_complete(self, future)
        if not future.result().accepted:
            self.get_logger().error('Arm goal rejected')
            return False

        result_future = future.result().get_result_async()
        rclpy.spin_until_future_complete(self, result_future)
        error_code = result_future.result().result.error_code
        self.get_logger().info(f'Arm done, error_code={error_code}')
        return error_code == 0


def main():
    parser = argparse.ArgumentParser(description='Move the arm to a joint pose')
    parser.add_argument('joints', nargs=3, type=float, metavar=('PAN', 'LIFT', 'ELBOW'),
                        help='target joint angles in radians')
    args = parser.parse_args()

    rclpy.init()
    client = ArmClient()
    ok = client.move(args.joints)
    client.destroy_node()
    rclpy.shutdown()
    sys.exit(0 if ok else 1)


if __name__ == '__main__':
    main()
