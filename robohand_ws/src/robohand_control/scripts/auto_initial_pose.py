#!/usr/bin/env python3
"""Publish AMCL's initial pose from Gazebo ground truth, automatically.

Kills the whole failure class where Nav2 is restarted with the robot away
from the origin: AMCL then starts with a wrong particle cloud, planning
fails, and nobody knows why. This node reads the ground-truth pose that
the sim bridge streams on /world/.../dynamic_pose/info and keeps
publishing it on /initialpose until AMCL answers on /amcl_pose.

Launched from nav.launch.py with a small delay. Harmless if run twice.
"""

import math
import re
import subprocess
import time

import rclpy
from rclpy.duration import Duration
from rclpy.node import Node
from geometry_msgs.msg import PoseWithCovarianceStamped

POSE_TOPIC = '/world/robohand_warehouse/dynamic_pose/info'
PUBLISH_PERIOD = 2.0     # s between /initialpose sends
GIVE_UP = 60.0           # s to wait for AMCL to answer


class AutoInitialPose(Node):
    def __init__(self):
        super().__init__('auto_initial_pose')
        self.pub = self.create_publisher(PoseWithCovarianceStamped, '/initialpose', 1)
        self.create_subscription(
            PoseWithCovarianceStamped, '/amcl_pose', self._on_amcl, 1)
        self.amcl_alive = False
        self.last_send = 0.0
        self.start = time.time()

    def _on_amcl(self, _msg):
        self.amcl_alive = True

    def ground_truth(self):
        """(x, y, qz, qw) of the robot from `gz topic`, early-exit awk
        (the ros_gz TF bridge drops entity names, so no name lookup there)."""
        awk = ('/name: "robohand"/ {f=1; print; next} '
               'f {print; if (/w:/) exit}')
        try:
            out = subprocess.run(
                ['bash', '-c',
                 f"timeout 5 gz topic -e -t {POSE_TOPIC} | awk '{awk}'"],
                capture_output=True, text=True, timeout=7).stdout
        except Exception:
            return None
        pb = re.search(r'position\s*\{(.*?)\}', out, re.S)
        # awk exits right after the `w:` line -> orientation block has no
        # closing brace in `out`; don't require one.
        ob = re.search(r'orientation\s*\{(.*)', out, re.S)
        if not pb or not ob:
            return None

        def g(block, key):
            mm = re.search(rf'{key}:\s*([-\d.eE+]+)', block.group(1))
            return float(mm.group(1)) if mm else 0.0

        return (g(pb, 'x'), g(pb, 'y'), g(ob, 'z'), g(ob, 'w'))


def main():
    rclpy.init()
    n = AutoInitialPose()
    # give map_server/amcl a moment to come up
    time.sleep(3.0)
    sent = 0
    try:
        while rclpy.ok() and time.time() - n.start < GIVE_UP:
            rclpy.spin_once(n, timeout_sec=0.2)
            if n.amcl_alive and sent > 0:
                break
            if time.time() - n.last_send < PUBLISH_PERIOD:
                continue
            gt = n.ground_truth()
            if gt is None:
                n.get_logger().warning('no ground truth yet, retrying...')
                continue
            x, y, qz, qw = gt
            msg = PoseWithCovarianceStamped()
            msg.header.frame_id = 'map'
            # Stamp 0.3 s in the PAST: AMCL looks up odom->base at this
            # stamp, and sim TF always lags "now" by 10-20 ms — a "now"
            # stamp gets rejected with "extrapolation into the future".
            msg.header.stamp = (n.get_clock().now() -
                                Duration(seconds=0.3)).to_msg()
            msg.pose.pose.position.x = x
            msg.pose.pose.position.y = y
            msg.pose.pose.orientation.z = qz
            msg.pose.pose.orientation.w = qw
            msg.pose.covariance[0] = 0.25
            msg.pose.covariance[7] = 0.25
            msg.pose.covariance[35] = 0.07
            n.pub.publish(msg)
            n.last_send = time.time()
            sent += 1
            yaw = math.degrees(2.0 * math.atan2(qz, qw))
            n.get_logger().info(
                f'initial pose from GT -> ({x:.3f}, {y:.3f}, {yaw:.1f} deg) '
                f'[send #{sent}]')
        n.get_logger().info(
            f'auto initial pose done ({sent} sent, amcl_alive={n.amcl_alive})')
    finally:
        n.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
