#!/usr/bin/env python3
"""Manual-mode manipulator server for RoboHand.

Subscribes to /manip_cmd (std_msgs/String) and executes arm / gripper
action goals, so BOTH remotes (web dashboard and keyboard teleop) can
operate the manipulator through one tiny message:

    gripper_open    jaws fully open (0.115 m)
    gripper_close   jaws fully closed (stalls on whatever it meets)
    arm_stow        HOME            - arm straight up (drive pose)
    arm_hover       pre-grasp hover - 0.10 m above the floor pick spot
    arm_floor       floor grasp     - jaws straddling the floor box
    arm_lift        lift            - raised clear of the deck rails
    arm_deck        over deck       - hovering above the cargo deck
    arm_deck_grasp  deck grasp      - jaws around the box on the deck

Safety contract (same as the drive channels):
    * commands are executed ONLY while /robot_mode == "manual" — during
      an auto mission the pick/carry demo owns the action servers;
    * one goal at a time, extras are queued FIFO;
    * poses come straight from pick_carry_demo so manual and automatic
      grasps use identical joint targets.

Run: ros2 launch robohand_control rc.launch.py   (included there)
"""

import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from control_msgs.action import FollowJointTrajectory, ParallelGripperCommand
from sensor_msgs.msg import JointState
from std_msgs.msg import String
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

# identical targets to the pick/carry mission (single source of truth)
from pick_carry_demo import (
    ARM_JOINTS, GRIP_OPEN, HOME, T_deck_grasp, T_deck_pre, T_ground,
    T_lift, T_pre,
)

GRIP_CLOSE = 0.0           # full close; stalls on the 0.06 m box anyway
ARM_TRAJ_TIME = 3.0        # s, same as arm_client.py
SERVER_WAIT = 5.0          # s to wait for an action server

# command -> human label + payload, computed once (poses are static)
ARM_POSES = {
    'arm_stow':       ('stow', HOME),
    'arm_hover':      ('pre-grasp hover', T_pre()),
    'arm_floor':      ('floor grasp', T_ground()),
    'arm_lift':       ('lift', T_lift()),
    'arm_deck':       ('over deck', T_deck_pre()),
    'arm_deck_grasp': ('deck grasp', T_deck_grasp()),
}
GRIP_GOALS = {
    'gripper_open':  ('open', GRIP_OPEN),
    'gripper_close': ('close', GRIP_CLOSE),
}
VALID_COMMANDS = tuple(ARM_POSES) + tuple(GRIP_GOALS)


class ManipServer(Node):
    """Mode-gated, one-at-a-time arm/gripper goal executor."""

    def __init__(self):
        super().__init__('manip_server')
        self.arm = ActionClient(
            self, FollowJointTrajectory, '/arm_controller/follow_joint_trajectory')
        self.grip = ActionClient(
            self, ParallelGripperCommand, '/gripper_controller/gripper_cmd')
        self.create_subscription(
            String, '/manip_cmd', self._on_cmd, 10)
        # transient_local: latch onto mode_manager's current mode at once
        self.create_subscription(
            String, '/robot_mode', self._on_mode,
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))

        self.mode = None        # None until the first /robot_mode arrives
        self.busy = False       # a goal chain is in flight
        self.queue = []         # pending command names (FIFO)
        self.get_logger().info(
            f'manip server ready — {len(VALID_COMMANDS)} commands on /manip_cmd')

    # ------------------------------------------------------------ callbacks
    def _on_mode(self, msg: String):
        m = (msg.data or '').strip().lower()
        if m != self.mode:
            prev, self.mode = self.mode, m
            if prev is not None:
                self.get_logger().info(f'mode {prev} -> {m}')

    def _on_cmd(self, msg: String):
        cmd = (msg.data or '').strip().lower()
        if cmd not in VALID_COMMANDS:
            self.get_logger().warning(
                f'unknown command {msg.data!r} (want one of {VALID_COMMANDS})')
            return
        if self.mode != 'manual':
            # never fight a mission for the action servers
            self.get_logger().warning(
                f'refused {cmd}: mode is {self.mode or "unknown"}, not manual')
            return
        if self.busy:
            self.queue.append(cmd)
            self.get_logger().info(f'{cmd} queued (a goal is running)')
            return
        self._start(cmd)

    # ------------------------------------------------------ goal lifecycle
    def _start(self, cmd: str):
        self.busy = True
        if cmd in ARM_POSES:
            label, positions = ARM_POSES[cmd]
            self.get_logger().info(f'arm [{label}] -> '
                                   f'[{", ".join(f"{p:.3f}" for p in positions)}]')
            goal = FollowJointTrajectory.Goal()
            traj = JointTrajectory()
            traj.joint_names = list(ARM_JOINTS)
            pt = JointTrajectoryPoint()
            pt.positions = [float(p) for p in positions]
            pt.velocities = [0.0] * len(ARM_JOINTS)
            pt.time_from_start.sec = int(ARM_TRAJ_TIME)
            traj.points.append(pt)
            goal.trajectory = traj
            fut = self.arm.send_goal_async(goal)
            fut.add_done_callback(lambda f, c=cmd: self._on_goal(c, f))
        else:
            label, position = GRIP_GOALS[cmd]
            self.get_logger().info(f'gripper [{label}] target={position:.3f}')
            goal = ParallelGripperCommand.Goal()
            goal.command = JointState()
            goal.command.name = ['left_finger_joint']
            goal.command.position = [float(position)]
            goal.command.effort = [50.0]
            fut = self.grip.send_goal_async(goal)
            fut.add_done_callback(lambda f, c=cmd: self._on_goal(c, f))

    def _on_goal(self, cmd, future):
        """Goal accepted? -> watch the result. Rejected -> next in queue."""
        try:
            handle = future.result()
            accepted = handle is not None and handle.accepted
        except Exception as e:                      # noqa: BLE001
            self.get_logger().error(f'{cmd}: send_goal failed: {e}')
            accepted = False
        if not accepted:
            self.get_logger().error(f'{cmd}: goal REJECTED by controller')
            self._finish(cmd)
            return
        res_fut = handle.get_result_async()
        res_fut.add_done_callback(lambda f, c=cmd: self._on_result(c, f))

    def _on_result(self, cmd, future):
        try:
            result = future.result().result
            if cmd in ARM_POSES:
                self.get_logger().info(
                    f'{cmd} done, error_code={result.error_code}')
            else:
                pos = (result.state.position[0]
                       if result.state.position else float('nan'))
                self.get_logger().info(
                    f'{cmd} done: jaw={pos:.3f} m '
                    f'stalled={result.stalled} reached={result.reached_goal}')
        except Exception as e:                      # noqa: BLE001
            self.get_logger().error(f'{cmd}: result failed: {e}')
        self._finish(cmd)

    def _finish(self, cmd):
        self.busy = False
        if self.queue:
            nxt = self.queue.pop(0)
            self.get_logger().info(f'running queued command {nxt}')
            self._start(nxt)


def main():
    rclpy.init()
    node = ManipServer()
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
