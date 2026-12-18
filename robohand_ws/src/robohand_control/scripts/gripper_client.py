#!/usr/bin/env python3
"""Open or close the RoboHand parallel gripper.

Uses control_msgs/action/ParallelGripperCommand (the gripper action
controller in ros2_control >= 2.x replaced the old GripperCommand action).

Usage:
    ros2 run robohand_control gripper_client.py --open
    ros2 run robohand_control gripper_client.py --close
    ros2 run robohand_control gripper_client.py --position 0.02   # meters of jaw travel
"""

import argparse
import sys

import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from control_msgs.action import ParallelGripperCommand
from sensor_msgs.msg import JointState


class GripperClient(Node):
    def __init__(self):
        super().__init__('gripper_client')
        self._client = ActionClient(
            self, ParallelGripperCommand, '/gripper_controller/gripper_cmd')

    def move(self, position: float, max_effort: float = 50.0) -> bool:
        self.get_logger().info('Waiting for gripper action server...')
        if not self._client.wait_for_server(timeout_sec=10.0):
            self.get_logger().error('Gripper action server not available')
            return False

        goal = ParallelGripperCommand.Goal()
        goal.command = JointState()
        goal.command.name = ['left_finger_joint']
        goal.command.position = [position]
        goal.command.effort = [max_effort]

        self.get_logger().info(f'Sending gripper goal: position={position:.3f} m')
        future = self._client.send_goal_async(goal)
        rclpy.spin_until_future_complete(self, future)
        goal_handle = future.result()
        if not goal_handle.accepted:
            self.get_logger().error('Gripper goal rejected')
            return False

        result_future = goal_handle.get_result_async()
        rclpy.spin_until_future_complete(self, result_future)
        result = result_future.result().result
        pos = result.state.position[0] if result.state.position else float('nan')
        eff = result.state.effort[0] if result.state.effort else 0.0
        self.get_logger().info(
            f'Gripper done: position={pos:.3f} m, effort={eff:.1f}, '
            f'stalled={result.stalled}, reached_goal={result.reached_goal}'
        )
        return True


def main():
    parser = argparse.ArgumentParser(description='Control the parallel gripper')
    group = parser.add_mutually_exclusive_group(required=True)
    group.add_argument('--open', action='store_true', help='open the jaws fully')
    group.add_argument('--close', action='store_true', help='close the jaws fully')
    group.add_argument('--position', type=float, metavar='M',
                       help='jaw position in meters (0.0 = closed, 0.04 = open)')
    args = parser.parse_args()

    if args.open:
        position = 0.04
    elif args.close:
        position = 0.0
    else:
        position = args.position

    rclpy.init()
    client = GripperClient()
    ok = client.move(position)
    client.destroy_node()
    rclpy.shutdown()
    sys.exit(0 if ok else 1)


if __name__ == '__main__':
    main()
