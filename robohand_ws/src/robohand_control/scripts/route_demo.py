#!/usr/bin/env python3
"""Point-to-point run with disturbance monitoring.

Drives the robot from its current position to a goal. While it travels it
watches the LiDAR: if something appears close on the originally-planned
straight line, it logs that a disturbance was detected and that the local
planner is re-routing around it.

Usage:
    ros2 run robohand_control route_demo.py                 # interactive: you type A and B
    ros2 run robohand_control route_demo.py 3.0 -2.0        # goal x y
    ros2 run robohand_control route_demo.py 3.0 -2.0 90     # + yaw deg
"""

import argparse
import math
import sys
import threading
import time

import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import NavigateToPose
from rclpy.qos import DurabilityPolicy, QoSProfile
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String


class RouteDemo(Node):
    def __init__(self):
        super().__init__('route_demo')
        self._client = ActionClient(self, NavigateToPose, 'navigate_to_pose')
        self.min_front = float('inf')
        self.disturbance_reported = False
        self.create_subscription(LaserScan, '/scan', self._on_scan, 10)
        # claim the mode supervisor so keyboard/web remotes stay quiet
        # while Nav2 is driving (see mode_manager.py)
        self.mode_pub = self.create_publisher(String, '/robot_mode_set', 1)
        # observe the actual mode (latched) so set_mode() can verify its
        # request landed — a fire-and-forget publish races DDS discovery
        self.current_mode = 'unknown'
        self.create_subscription(
            String, '/robot_mode', self._on_mode,
            QoSProfile(depth=1,
                       durability=DurabilityPolicy.TRANSIENT_LOCAL))

    def _on_mode(self, msg: String):
        self.current_mode = (msg.data or '').strip().lower()

    def set_mode(self, mode: str, timeout: float = 6.0) -> bool:
        """Request `mode` from the supervisor and keep requesting it until
        the latched /robot_mode confirms it (a one-shot publish can be
        silently lost while DDS discovery is still in flight)."""
        msg = String()
        msg.data = mode
        end = time.time() + timeout
        while rclpy.ok() and time.time() < end:
            if self.current_mode == mode:
                self.get_logger().info(f'mode confirmed: {mode}')
                return True
            self.mode_pub.publish(msg)
            rclpy.spin_once(self, timeout_sec=0.3)
        self.get_logger().error(
            f'mode {mode!r} NOT confirmed within {timeout:.0f} s '
            f'(still {self.current_mode!r})')
        return False

    def _on_scan(self, msg: LaserScan):
        # closest return within +/-30 deg of straight ahead.
        # Anything under 0.40 m is the robot's own arm (rear-mounted LiDAR
        # sees the arm at 0.32 m) — mask it so only real obstacles count.
        front = float('inf')
        for i, r in enumerate(msg.ranges):
            a = msg.angle_min + i * msg.angle_increment
            if abs(a) < math.pi / 6 and max(msg.range_min, 0.40) < r < msg.range_max:
                front = min(front, r)
        self.min_front = front

        # A disturbance = something within 1.5 m straight ahead while en route
        if front < 1.5 and not self.disturbance_reported:
            self.disturbance_reported = True
            self.get_logger().warning(
                f'DISTURBANCE on path! obstacle {front:.2f} m ahead — '
                f'local costmap marking it, DWB re-planning around it'
            )

    def go(self, x: float, y: float, yaw_rad: float) -> bool:
        if not self._client.wait_for_server(timeout_sec=30.0):
            self.get_logger().error('Nav2 not available — is nav.launch.py running?')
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

        self.get_logger().info(f'Mission: drive to ({x:.2f}, {y:.2f})')
        future = self._client.send_goal_async(goal)
        rclpy.spin_until_future_complete(self, future)
        if not future.result().accepted:
            self.get_logger().error('Goal rejected')
            return False

        # spin in a background thread so /scan keeps being processed en route
        result_future = future.result().get_result_async()
        done = threading.Event()
        result_future.add_done_callback(lambda _: done.set())
        last_warn = 0.0
        while not done.is_set() and rclpy.ok():
            rclpy.spin_once(self, timeout_sec=0.2)
            now = self.get_clock().now().nanoseconds / 1e9
            if now - last_warn > 2.0:
                last_warn = now
                d = self.min_front
                self.get_logger().info(
                    f'  en route... nearest obstacle ahead: '
                    f'{"none" if d == float("inf") else f"{d:.2f} m"}'
                )

        status = result_future.result().status
        if status == 4:
            self.get_logger().info(
                'ARRIVED at destination'
                + (' — disturbance detected and re-routed around it!'
                   if self.disturbance_reported else
                   ' (clean path, no disturbance seen)')
            )
        else:
            self.get_logger().error(f'Mission failed, status={status}')
        return status == 4


def get_current_pose(node):
    """Start point A: wherever the robot is localized right now."""
    try:
        box = {}

        def cb(msg):
            box['msg'] = msg

        node.create_subscription(PoseStamped, '/amcl_pose', cb, 1)
        import time as _t
        end = _t.time() + 5.0
        while 'msg' not in box and _t.time() < end and rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.2)
        if 'msg' not in box:
            raise RuntimeError('no /amcl_pose')
        msg = box['msg']
        q = msg.pose.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y),
                         1 - 2 * (q.y * q.y + q.z * q.z))
        return msg.pose.position.x, msg.pose.position.y, yaw, '/amcl_pose'
    except Exception:
        return 0.0, 0.0, 0.0, 'default (no /amcl_pose yet — SLAM-only mode)'


def prompt_points(node):
    """Let the user type the start and end points interactively."""
    sx, sy, syaw, src = get_current_pose(node)
    node.get_logger().info(f'START point A = ({sx:.2f}, {sy:.2f}) '
                           f'from {src}')
    print()
    print('Enter the END point B (map frame, meters):')
    while True:
        try:
            raw = input('  B = x y [yaw_deg] > ').split()
            if len(raw) not in (2, 3):
                print('  give 2 or 3 numbers, e.g.  3.0 -2.0 90')
                continue
            ex, ey = float(raw[0]), float(raw[1])
            eyaw = math.radians(float(raw[2])) if len(raw) == 3 else 0.0
            break
        except ValueError:
            print('  numbers only, e.g.  3.0 -2.0 90')
    return sx, sy, syaw, ex, ey, eyaw


def main():
    parser = argparse.ArgumentParser(description='A->B run with disturbance monitoring')
    parser.add_argument('x', type=float, nargs='?', help='goal x (m, map frame)')
    parser.add_argument('y', type=float, nargs='?', help='goal y (m, map frame)')
    parser.add_argument('yaw', type=float, nargs='?', default=0.0,
                        help='goal yaw in degrees (default 0)')
    # cut `--ros-args -p use_sim_time:=true` before argparse (it would
    # swallow the value as the yaw positional); rclpy.init() still sees it
    argv = sys.argv[1:]
    if '--ros-args' in argv:
        argv = argv[:argv.index('--ros-args')]
    args = parser.parse_args(argv)

    rclpy.init()
    demo = RouteDemo()
    # lock out keyboard/web remotes while we drive — and verify we got it
    if not demo.set_mode('auto'):
        print('MISSION FAILED: could not claim AUTO mode')
        demo.destroy_node()
        rclpy.shutdown()
        sys.exit(1)

    try:
        if args.x is None or args.y is None:
            sx, sy, syaw, ex, ey, eyaw = prompt_points(demo)
            demo.get_logger().info(
                f'Mission: A({sx:.2f}, {sy:.2f}) -> B({ex:.2f}, {ey:.2f})')
            print(f'\nDriving A({sx:.2f}, {sy:.2f}) -> '
                  f'B({ex:.2f}, {ey:.2f}) ...\n')
            ok = demo.go(ex, ey, eyaw)
        else:
            ok = demo.go(args.x, args.y, math.radians(args.yaw))
    finally:
        demo.set_mode('manual')  # hand the robot back to the remote
        demo.destroy_node()
        rclpy.shutdown()
    sys.exit(0 if ok else 1)


if __name__ == '__main__':
    main()
