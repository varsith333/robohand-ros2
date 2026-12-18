#!/usr/bin/env python3
"""RoboHand manual/auto mode supervisor (single source of truth).

Holds the current drive mode as a std_msgs/String — "manual" (a human
drives via rc_teleop.py / rc_web.py) or "auto" (Nav2 / demo scripts
drive) — and makes it available to every consumer:

  * /robot_mode is published with depth 1 + transient_local, so late
    joiners get the last value immediately (latched), AND
  * the value is re-published at 2 Hz, so plain volatile subscribers
    and pollers work too.

Mode requests arrive on /robot_mode_set (std_msgs/String, "manual" or
"auto", case-insensitive, surrounding whitespace ignored).  Invalid
values are ignored and logged.  Transitions are logged: entering
manual is a warning (a human just took the wheel), entering auto is
info.

This node is a pure state holder: it never publishes cmd_vel and does
not interfere with any controller or demo script.  Arbitration is by
convention: every teleop/remote source checks /robot_mode and refuses
to publish while the mode is not "manual".

Usage:
    ros2 run robohand_control mode_manager.py
    ros2 launch robohand_control rc.launch.py      # mode_manager + rc_web

Topics:
    PUB /robot_mode      std_msgs/String  "manual" | "auto" (latched + 2 Hz)
    SUB /robot_mode_set  std_msgs/String  mode requests
"""

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String

VALID_MODES = ('manual', 'auto')
DEFAULT_MODE = 'manual'
REPUBLISH_PERIOD = 0.5      # s -> 2 Hz republish on top of the latch


class ModeManager(Node):
    """Pure state holder for the robot's manual/auto mode."""

    def __init__(self):
        super().__init__('mode_manager')
        self.mode = DEFAULT_MODE

        # depth 1 + transient_local = latched: a subscriber that starts
        # later still receives the current mode right away.
        latched = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.pub = self.create_publisher(String, '/robot_mode', latched)
        self.create_subscription(
            String, '/robot_mode_set', self._on_mode_set, 10)
        self.create_timer(REPUBLISH_PERIOD, self._republish)

        self.pub.publish(self._msg())
        self.get_logger().info(
            f'mode: {self.mode} (latched on /robot_mode, '
            f'republished every {REPUBLISH_PERIOD} s)')

    # ------------------------------------------------------------- helpers
    def _msg(self) -> String:
        msg = String()
        msg.data = self.mode
        return msg

    def _republish(self):
        """2 Hz refresh for volatile/polling subscribers."""
        self.pub.publish(self._msg())

    # ---------------------------------------------------------- requests
    def _on_mode_set(self, msg: String):
        req = (msg.data or '').strip().lower()
        if req not in VALID_MODES:
            self.get_logger().warning(
                f'ignoring invalid mode request {msg.data!r} '
                f'(want {" or ".join(VALID_MODES)})')
            return
        if req == self.mode:
            self.get_logger().info(f'mode already {req!r}, nothing to do')
            return

        prev, self.mode = self.mode, req
        if req == 'manual':
            self.get_logger().warning(
                f'MODE {prev} -> manual — a human has the wheel')
        else:
            self.get_logger().info(
                f'MODE {prev} -> auto — autonomy has the wheel')
        # push immediately; the 2 Hz timer is only a safety net
        self.pub.publish(self._msg())


def main():
    rclpy.init()
    node = ModeManager()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
