#!/usr/bin/env python3
"""Send the robot a navigation goal: drive from where it is to a target pose.

Run AFTER SLAM/localization is up (nav.launch.py or slam.launch.py).

Usage:
    ros2 run robohand_control nav_goal_client.py 3.0 -2.0          # x y
    ros2 run robohand_control nav_goal_client.py 3.0 -2.0 90       # x y yaw_deg
    ros2 run robohand_control nav_goal_client.py --here            # current pose (re-serve)
"""

import argparse
import math
import sys

import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import NavigateToPose


class NavGoalClient(Node):
    def __init__(self):
        super().__init__('nav_goal_client')
        self._client = ActionClient(self, NavigateToPose, 'navigate_to_pose')

    def go(self, x: float, y: float, yaw_rad: float) -> bool:
        self.get_logger().info('Waiting for navigate_to_pose action server...')
        if not self._client.wait_for_server(timeout_sec=30.0):
            self.get_logger().error('Nav2 action server not available. Is nav.launch.py running?')
            return False

        goal = NavigateToPose.Goal()
        pose = PoseStamped()
        pose.header.frame_id = 'map'
        pose.header.stamp = self.get_clock().now().to_msg()
        pose.pose.position.x = x
        pose.pose.position.y = y
        pose.pose.orientation.z = math.sin(yaw_rad / 2.0)
        pose.pose.orientation.w = math.cos(yaw_rad / 2.0)
        goal.pose = pose

        self.get_logger().info(f'Navigating to ({x:.2f}, {y:.2f}) yaw={math.degrees(yaw_rad):.0f} deg')
        future = self._client.send_goal_async(goal)
        rclpy.spin_until_future_complete(self, future)
        if not future.result().accepted:
            self.get_logger().error('Goal rejected')
            return False

        result_future = future.result().get_result_async()
        rclpy.spin_until_future_complete(self, result_future)
        status = result_future.result().status
        self.get_logger().info(f'Navigation finished with status={status} (4 = SUCCEEDED)')
        return status == 4


def main():
    parser = argparse.ArgumentParser(description='Navigate the robot to a map pose')
    parser.add_argument('x', type=float, nargs='?', help='goal x (meters, map frame)')
    parser.add_argument('y', type=float, nargs='?', help='goal y (meters, map frame)')
    parser.add_argument('yaw', type=float, nargs='?', default=0.0,
                        help='goal yaw in DEGREES (default 0)')
    parser.add_argument('--here', action='store_true',
                        help='use the robot current pose from /amcl_pose as the goal')
    args = parser.parse_args()

    rclpy.init()
    client = NavGoalClient()

    if args.here:
        try:
            box = {}

            def _cb(msg):
                box['msg'] = msg

            client.create_subscription(PoseStamped, '/amcl_pose', _cb, 1)
            import time as _t
            end = _t.time() + 10.0
            while 'msg' not in box and _t.time() < end and rclpy.ok():
                rclpy.spin_once(client, timeout_sec=0.2)
            if 'msg' not in box:
                raise RuntimeError('no /amcl_pose')
            msg = box['msg']
            q = msg.pose.orientation
            yaw = math.atan2(2 * (q.w * q.z + q.x * q.y),
                             1 - 2 * (q.y * q.y + q.z * q.z))
            x, y = msg.pose.position.x, msg.pose.position.y
        except Exception:
            client.get_logger().error('No /amcl_pose received — is localization running?')
            rclpy.shutdown()
            sys.exit(1)
    else:
        if args.x is None or args.y is None:
            parser.error('give X Y (or --here)')
        x, y, yaw = args.x, args.y, math.radians(args.yaw)

    ok = client.go(x, y, yaw)
    client.destroy_node()
    rclpy.shutdown()
    sys.exit(0 if ok else 1)


if __name__ == '__main__':
    main()
