#!/usr/bin/env python3
"""Keyboard remote control for RoboHand (drives only in MANUAL mode).

teleop_twist_keyboard-style terminal teleop, adapted to this robot:

  * publishes geometry_msgs/TwistStamped on /diff_drive_controller/cmd_vel
    (the ros2_control diff-drive controller has no plain-Twist subscriber),
  * drives ONLY while /robot_mode == "manual"; in auto mode it prints
    "(AUTO mode — press m to take manual control)" and stays silent,
  * dead-man safety: the last command is re-sent at a steady 50 Hz while
    keys repeat, and a zero twist is published after 0.5 s without keys
    (or immediately on space / on leaving manual mode).

Keys:
    w / up-arrow      drive forward          s / down-arrow  drive back
    d / right-arrow   turn right             left-arrow      turn left
    space             stop immediately
    + / -             speed up / down: 0.05 m/s steps between 0.05 and
                      0.60 m/s linear, angular = 2x linear capped at
                      1.2 rad/s
    m                 request MANUAL mode (-> /robot_mode_set)
    a                 request AUTO mode   (-> /robot_mode_set)
    o / g             gripper OPEN / CLOSE        (-> /manip_cmd)
    1 2 3 4 5 6       arm: park up, above the box, down onto box,
                      raise up, over cargo deck, down onto deck box
    q / Ctrl-C        quit (publishes stop first)

Note: 'a' is claimed by the AUTO request, so turning left lives on the
left-arrow key ('d' still turns right). Arm/gripper keys are refused
outside manual mode, exactly like driving.

Usage:
    ros2 run robohand_control rc_teleop.py      # needs an interactive TTY
"""

import select
import sys
import termios
import time
import tty

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from geometry_msgs.msg import TwistStamped
from std_msgs.msg import String

LOOP_HZ = 50.0           # main loop rate (Hz)
KEY_TIMEOUT = 0.5        # s without keys before the dead-man stop
LIN_MIN, LIN_MAX, LIN_STEP = 0.05, 0.60, 0.05   # m/s
ANG_RATIO, ANG_MAX = 2.0, 1.2                   # rad/s = ratio * linear
HINT_INTERVAL = 1.0      # s between repeated "can't drive" hints

# key -> (linear sign, angular sign); arrows arrive as ESC [ A/B/C/D
ARROW_KEYS = {'[A': 'UP', '[B': 'DOWN', '[C': 'RIGHT', '[D': 'LEFT'}
MOVE_KEYS = {
    'w': (1, 0), 'UP': (1, 0),
    's': (-1, 0), 'DOWN': (-1, 0),
    'd': (0, -1), 'RIGHT': (0, -1),
    'LEFT': (0, 1),
}

# key -> /manip_cmd payload (see manip_server.py); gripper keys are
# 'o' pen / 'g' rasp so they sit next to the home row
MANIP_KEYS = {
    'o': 'gripper_open', 'g': 'gripper_close',
    '1': 'arm_stow', '2': 'arm_hover', '3': 'arm_floor',
    '4': 'arm_lift', '5': 'arm_deck', '6': 'arm_deck_grasp',
}
MANIP_LABELS = {
    'gripper_open': 'gripper OPEN', 'gripper_close': 'gripper CLOSE',
    'arm_stow': 'arm PARK (straight up, safe to drive)',
    'arm_hover': 'arm ABOVE THE BOX (ready to grab)',
    'arm_floor': 'arm DOWN ONTO BOX (jaws around it)',
    'arm_lift': 'arm RAISE (box lifted clear)',
    'arm_deck': 'arm OVER CARGO DECK',
    'arm_deck_grasp': 'arm DOWN ON DECK (grab box from deck)',
}


class Teleop(Node):
    """Keyboard teleop node: mode-gated TwistStamped publisher."""

    def __init__(self):
        super().__init__('rc_teleop')
        self.cmd_pub = self.create_publisher(
            TwistStamped, '/diff_drive_controller/cmd_vel', 10)
        self.mode_pub = self.create_publisher(String, '/robot_mode_set', 10)
        self.manip_pub = self.create_publisher(String, '/manip_cmd', 10)
        # transient_local so we latch onto mode_manager's current mode
        # even if this node starts before the next 2 Hz republish.
        self.create_subscription(
            String, '/robot_mode', self._on_mode,
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))

        self.mode = None          # None until the first /robot_mode arrives
        self.cmd = None           # active (x, z) command, None = stopped
        self.last_move = None     # last movement key, for speed re-scaling
        self.last_key = 0.0       # monotonic time of the last drive key
        self.lin = 0.25           # current linear speed (m/s)
        self.ang = min(ANG_MAX, ANG_RATIO * self.lin)
        self.quit = False
        self._last_hint = 0.0

    # ------------------------------------------------------------ callbacks
    def _on_mode(self, msg: String):
        m = (msg.data or '').strip().lower()
        if m == self.mode:
            return
        prev, self.mode = self.mode, m
        if prev is None:
            self.get_logger().info(f'mode: {m} (initial)')
        else:
            self.get_logger().info(f'mode {prev} -> {m}')
        if m != 'manual':
            # leaving manual: never keep a motion command armed
            if self.cmd is not None:
                self._publish(0.0, 0.0)
                self.cmd = None
            print('(AUTO mode — press m to take manual control)')

    # ------------------------------------------------------------ publishing
    def _publish(self, x: float, z: float):
        msg = TwistStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.twist.linear.x = float(x)
        msg.twist.angular.z = float(z)
        self.cmd_pub.publish(msg)

    def _request_mode(self, mode: str):
        msg = String()
        msg.data = mode
        self.mode_pub.publish(msg)
        print(f'requested {mode.upper()} mode '
              '(mode_manager confirms it on /robot_mode)')

    def _hint_blocked(self):
        """Tell the operator why nothing is moving (throttled)."""
        now = time.monotonic()
        if now - self._last_hint < HINT_INTERVAL:
            return
        self._last_hint = now
        if self.mode == 'auto':
            print('(AUTO mode — press m to take manual control)')
        elif self.mode is None:
            print('(no /robot_mode yet — is mode_manager running?)')
        else:
            print(f'(unknown mode {self.mode!r} — not driving)')

    def _bump_speed(self, direction: int):
        self.lin = round(min(LIN_MAX, max(LIN_MIN,
                                          self.lin + direction * LIN_STEP)), 3)
        self.ang = min(ANG_MAX, ANG_RATIO * self.lin)
        print(f'speed: linear {self.lin:.2f} m/s, '
              f'angular {self.ang:.2f} rad/s')
        if self.cmd is not None and self.last_move in MOVE_KEYS:
            self.cmd = self._cmd_for(self.last_move)

    def _cmd_for(self, key: str):
        sx, sz = MOVE_KEYS[key]
        return (sx * self.lin, sz * self.ang)

    # ------------------------------------------------------------- key input
    def _handle_key(self, ch: str):
        if ch == '\x03':                 # Ctrl-C (raw mode swallows SIGINT)
            self.quit = True
            return
        if ch == '\x1b':                 # arrow key: ESC [ A/B/C/D
            seq = ''
            while len(seq) < 2:
                r, _, _ = select.select([sys.stdin], [], [], 0.02)
                if not r:
                    break
                seq += sys.stdin.read(1)
            ch = ARROW_KEYS.get(seq, '')
            if not ch:
                return
        if ch in ('q', 'Q'):
            self.quit = True
            return
        if ch in ('m', 'M'):
            self._request_mode('manual')
            return
        if ch in ('a', 'A'):
            self._request_mode('auto')
            return
        if ch == ' ':                    # immediate stop
            self.cmd = None
            if self.mode == 'manual':
                self._publish(0.0, 0.0)
                print('stop')
            else:
                self._hint_blocked()
            return
        if ch in ('+', '='):
            self._bump_speed(+1)
            return
        if ch in ('-', '_'):
            self._bump_speed(-1)
            return
        if ch in MANIP_KEYS:
            if self.mode != 'manual':
                self._hint_blocked()
                return
            payload = MANIP_KEYS[ch]
            msg = String()
            msg.data = payload
            self.manip_pub.publish(msg)
            print(f'sent: {MANIP_LABELS[payload]}')
            return
        if ch in MOVE_KEYS:
            if self.mode != 'manual':
                self._hint_blocked()
                return
            self.last_move = ch
            self.cmd = self._cmd_for(ch)
            self.last_key = time.monotonic()

    def _drain_keys(self):
        """Read every key waiting on stdin (non-blocking)."""
        while True:
            r, _, _ = select.select([sys.stdin], [], [], 0.0)
            if not r:
                return
            ch = sys.stdin.read(1)
            if not ch:
                return
            self._handle_key(ch)
            if self.quit:
                return

    # ------------------------------------------------------- dead-man check
    def _service(self):
        """Publish the armed command, or the dead-man / mode-gate stop."""
        if self.cmd is None:
            return
        if self.mode != 'manual':
            self._publish(0.0, 0.0)      # mode flipped while driving
            self.cmd = None
        elif time.monotonic() - self.last_key > KEY_TIMEOUT:
            self._publish(0.0, 0.0)      # keys stopped repeating -> stop
            self.cmd = None
        else:
            self._publish(*self.cmd)

    def print_help(self):
        print('RoboHand rc_teleop — drives only while mode is MANUAL')
        print('  move:  w / up fwd    s / down back    '
              'd / right turn    left-arrow turn left')
        print('  stop:  space         speed: + / -   '
              f'(now {self.lin:.2f} m/s / {self.ang:.2f} rad/s)')
        print('  grip:  o = open jaws   g = close jaws')
        print('  arm:   1 = park up          2 = above the box (ready to grab)')
        print('         3 = down onto box    4 = raise up (box lifted)')
        print('         5 = over cargo deck  6 = down onto deck box')
        print('  mode:  m = manual    a = auto')
        print('  quit:  q or Ctrl-C')


def main():
    if not sys.stdin.isatty():
        print('ERROR: rc_teleop needs an interactive terminal — stdin is '
              'not a TTY.\nRun it directly in a terminal, e.g.\n'
              '  ros2 run robohand_control rc_teleop.py', file=sys.stderr)
        return 1

    rclpy.init()
    node = Teleop()
    node.print_help()
    fd = sys.stdin.fileno()
    old_attrs = termios.tcgetattr(fd)
    try:
        tty.setraw(fd)
        while rclpy.ok() and not node.quit:
            # wait for a key (or the loop tick), then drain everything
            select.select([sys.stdin], [], [], 1.0 / LOOP_HZ)
            node._drain_keys()
            rclpy.spin_once(node, timeout_sec=0.0)
            node._service()
    except KeyboardInterrupt:
        pass
    finally:
        # leave the robot stopped — but only touch cmd_vel if we own it
        # (manual mode); in auto mode the autonomy stack drives it
        try:
            if node.mode == 'manual':
                for _ in range(3):
                    node._publish(0.0, 0.0)
                    rclpy.spin_once(node, timeout_sec=0.1)
        except Exception:
            pass
        termios.tcsetattr(fd, termios.TCSADRAIN, old_attrs)
        print()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0


if __name__ == '__main__':
    sys.exit(main())
