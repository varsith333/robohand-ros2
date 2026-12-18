#!/usr/bin/env python3
"""RoboHand full mission: PICK the red box -> CARRY it on the cargo deck ->
drive A->B (detouring around the roadblock) -> UNLOAD at B.

Sequence
  1. Nav2 drives to the approach pose in front of the red box (1.5, -1.0).
  2. Closed-loop alignment on Gazebo ground truth parks the box exactly
     D_GRASP ahead and Y_OFF left of the gripper centreline (AMCL's ~7 cm
     error is not good enough for a 0.10 m jaw opening; ground truth is).
  3. Arm: pre-grasp above the box -> descend -> close the jaws. A stall at
     ~0.075 m jaw position means the 0.06 m box is between the fingers.
  4. Lift -> swing over the cargo deck -> lower -> release -> stow arm.
  5. Nav2 drives to B; the LiDAR monitor reports the roadblock detour.
  6. Unload: grasp the box off the deck -> swing forward -> set it down in
     front of the robot -> release -> stow.
  7. Ground-truth verification of robot and box.

Usage:
    ros2 run robohand_control pick_carry_demo.py            # B (1.5,-1.0) -> C (3,-2)
    ros2 run robohand_control pick_carry_demo.py 3.0 -2.0   # custom C
    ros2 run robohand_control pick_carry_demo.py 0.0 0.0 --pick 1.0 2.0
                                                            # custom B and C
"""

import argparse
import math
import re
import subprocess
import sys
import time

import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from control_msgs.action import FollowJointTrajectory, ParallelGripperCommand
from geometry_msgs.msg import PoseStamped, TwistStamped
from nav2_msgs.action import NavigateToPose
from sensor_msgs.msg import JointState, LaserScan
from std_msgs.msg import String
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

# ---------------- geometry (must match robohand.urdf.xacro) ----------------
SH_X = 0.155        # shoulder-pan axis, x offset from base_footprint
SH_Z = 0.38         # shoulder-lift pivot height above the ground (m)
L1 = 0.30           # shoulder -> elbow (m)
L2 = 0.36           # elbow -> jaw centre (0.26 forearm + 0.10 to jaw middle)
D_GRASP = 0.454     # box-centre distance ahead of robot origin for a grasp
Y_OFF = 0.0575      # box centre must sit this far LEFT of the centreline:
                    # mid-point of the OPEN gap (fixed finger inner face at
                    # +0.0075, moving finger at +0.1075) -> 20 mm clearance
                    # on both sides while descending. On close, the moving
                    # finger pushes the box to +0.0375 (tight grip centre).

ARM_JOINTS = ['shoulder_pan_joint', 'shoulder_lift_joint', 'elbow_joint']
GRIP_OPEN = 0.115           # jaw opening (0.10 m clear gap)
GRIP_SQUEEZE = 0.03         # close target: stalls on the 0.06 m box
GRIP_GRABBED_MIN = 0.055    # jaw position > this while stalling = box held

BOX = (1.5, -1.0)           # red cube in warehouse.sdf (default pick point B)
APPROACH = (BOX[0] + D_GRASP, BOX[1], math.pi)   # Nav2 goal: 0.454 m east
                                                 # of the box, facing it

POSE_TOPIC = '/world/robohand_warehouse/dynamic_pose/info'


def wrap(a: float) -> float:
    return (a + math.pi) % (2.0 * math.pi) - math.pi


def ik2(x: float, z: float):
    """2-link IK in the arm plane. Returns (shoulder_lift, elbow) angles
    measured from straight-up / straight-forward, elbow sign +1 (the
    configuration validated against the deck and ground targets)."""
    r = math.hypot(x, z)
    c = max(-1.0, min(1.0, (r * r - L1 * L1 - L2 * L2) / (2.0 * L1 * L2)))
    e = math.acos(c)
    base = math.atan2(x, z)
    a1 = math.atan2(L2 * math.sin(e), L1 + L2 * math.cos(e))
    return base - a1, e


def joints(pan: float, tx: float, tz: float):
    """Arm joint triple for a target (tx, tz) in the arm plane at yaw `pan`."""
    t1, t2 = ik2(tx, tz)
    return [pan, t1, t2]


# Named arm targets (tx = x in arm plane, tz = height of the JAW CENTRE)
def T_ground(z=0.045):        # jaws straddling the box on the floor / deck
    return joints(0.0, D_GRASP - SH_X, z - SH_Z)


def T_pre():                  # jaws 0.10 m above the floor box, ready to drop
    return joints(0.0, D_GRASP - SH_X, 0.145 - SH_Z)


def T_lift():                 # box raised clear of the deck rails, pan = 0
    return joints(0.0, 0.25, 0.40 - SH_Z)


def T_deck_pre():             # above the cargo deck, pan = pi
    return joints(math.pi, 0.185, 0.40 - SH_Z)


def T_deck_grasp():           # jaws around the box sitting on the deck
    # pan offset: the fixed finger sits on the centreline, so the OPEN gap
    # mid-point is 57.5 mm left of it. Shifting the pan by -0.059 rad
    # (~20 mm at 0.34 m radius) centres the open gap on the box for the
    # unload re-grasp; the box lands20 mm off-centre too, so placement and
    # re-grasp use the SAME pose. Kept off T_deck_pre: the pan sweep to the
    # hover pose must stay on the centreline (LiDAR mast is there).
    return joints(math.pi - 0.059, 0.185, 0.31 - SH_Z)


HOME = [0.0, 0.0, 0.0]        # arm straight up = stowed (spawn pose too)


class Mission(Node):
    def __init__(self):
        super().__init__('pick_carry_demo')
        self.nav = ActionClient(self, NavigateToPose, 'navigate_to_pose')
        self.arm = ActionClient(
            self, FollowJointTrajectory, '/arm_controller/follow_joint_trajectory')
        self.grip = ActionClient(
            self, ParallelGripperCommand, '/gripper_controller/gripper_cmd')

        self.create_subscription(LaserScan, '/scan', self._on_scan, 10)
        self.cmd_pub = self.create_publisher(
            TwistStamped, '/diff_drive_controller/cmd_vel', 10)
        # claim the mode supervisor: while the mission runs, the keyboard
        # and web remotes must not fight Nav2 for the cmd_vel stream
        self.mode_pub = self.create_publisher(String, '/robot_mode_set', 1)
        # observe the actual mode (latched) so set_mode() can verify its
        # request landed — a fire-and-forget publish races DDS discovery
        self.current_mode = 'unknown'
        self.create_subscription(
            String, '/robot_mode', self._on_mode,
            QoSProfile(depth=1,
                       durability=DurabilityPolicy.TRANSIENT_LOCAL))

        self.min_front = float('inf')
        self.disturbance = False
        self.gt_via = 'none'

    # ------------------------------------------------------------ sensing
    def _on_scan(self, msg: LaserScan):
        front = float('inf')
        for i, r in enumerate(msg.ranges):
            a = msg.angle_min + i * msg.angle_increment
            if abs(a) < math.pi / 6 and max(msg.range_min, 0.40) < r < msg.range_max:
                front = min(front, r)
        self.min_front = front
        if front < 1.5 and not self.disturbance:
            self.disturbance = True
            self.get_logger().warning(
                f'DISTURBANCE on path! obstacle {front:.2f} m ahead - '
                f'local costmap marking it, DWB re-planning around it')

    def gt_full(self, name: str, timeout: float = 5.0, max_age: float = 2.0):
        """(x, y, z, yaw) of a Gazebo entity in the world (= map) frame.
        Read from `gz topic` with an early-exit awk so we get one pose in
        ~0.3 s instead of waiting out the timeout (the ros_gz TF bridge
        drops entity names, so it cannot be used for name lookups)."""
        pose = self._gz_pose(name)
        if pose is not None:
            self.gt_via = 'gz topic'
            return pose
        self.get_logger().error(f'no ground truth for {name!r}')
        return None

    def gt_pose(self, name: str, timeout: float = 5.0, max_age: float = 2.0):
        """(x, y, yaw) — the common case."""
        p = self.gt_full(name, timeout, max_age)
        return None if p is None else (p[0], p[1], p[3])

    def _gz_pose(self, name: str):
        # awk prints the matching entity's pose block and exits; gz then
        # dies on SIGPIPE, so we get one pose in ~0.3 s instead of the
        # full timeout (the naive `timeout 4 gz topic -e` always waits 4 s).
        awk = (f'/name: "{name}"/ {{f=1; print; next}} '
               'f {print; if (/w:/) exit}')
        try:
            out = subprocess.run(
                ['bash', '-c',
                 f"timeout 5 gz topic -e -t {POSE_TOPIC} | awk '{awk}'"],
                capture_output=True, text=True, timeout=7).stdout
        except Exception:
            return None
        pb = re.search(r'position\s*\{(.*?)\}', out, re.S)
        # no closing-brace requirement: awk exits right after the `w:` line,
        # so the orientation block is often unterminated in `out`.
        ob = re.search(r'orientation\s*\{(.*)', out, re.S)
        if not pb or not ob:
            return None

        def g(block, key):
            mm = re.search(rf'{key}:\s*([-\d.eE+]+)', block.group(1))
            return float(mm.group(1)) if mm else 0.0

        x, y, z = g(pb, 'x'), g(pb, 'y'), g(pb, 'z')
        qz, qw = g(ob, 'z'), g(ob, 'w')
        return x, y, z, 2.0 * math.atan2(qz, qw)

    # ------------------------------------------------------- arm + gripper
    def arm_move(self, target, label: str) -> bool:
        if not self.arm.wait_for_server(timeout_sec=10.0):
            self.get_logger().error('arm action server missing')
            return False
        goal = FollowJointTrajectory.Goal()
        traj = JointTrajectory()
        traj.joint_names = list(ARM_JOINTS)
        pt = JointTrajectoryPoint()
        pt.positions = [float(v) for v in target]
        pt.velocities = [0.0] * len(ARM_JOINTS)
        pt.time_from_start.sec = 3
        pt.time_from_start.nanosec = 0
        traj.points.append(pt)
        goal.trajectory = traj

        fut = self.arm.send_goal_async(goal)
        rclpy.spin_until_future_complete(self, fut, timeout_sec=15.0)
        gh = fut.result()
        if gh is None or not gh.accepted:
            self.get_logger().error(f'arm goal rejected ({label})')
            return False
        rf = gh.get_result_async()
        rclpy.spin_until_future_complete(self, rf, timeout_sec=30.0)
        res = rf.result()
        code = res.result.error_code if res else -1
        self.get_logger().info(
            f'arm [{label}] -> {[round(v, 3) for v in target]} '
            f'error_code={code}')
        return code == 0

    def gripper_move(self, pos: float, label: str):
        """Returns (ok, jaw_position, stalled)."""
        if not self.grip.wait_for_server(timeout_sec=10.0):
            self.get_logger().error('gripper action server missing')
            return False, float('nan'), False
        goal = ParallelGripperCommand.Goal()
        goal.command = JointState()
        goal.command.name = ['left_finger_joint']
        goal.command.position = [float(pos)]
        goal.command.effort = [50.0]

        fut = self.grip.send_goal_async(goal)
        rclpy.spin_until_future_complete(self, fut, timeout_sec=15.0)
        gh = fut.result()
        if gh is None or not gh.accepted:
            self.get_logger().error(f'gripper goal rejected ({label})')
            return False, float('nan'), False
        rf = gh.get_result_async()
        rclpy.spin_until_future_complete(self, rf, timeout_sec=30.0)
        res = rf.result()
        if res is None:
            self.get_logger().error(f'gripper result timeout ({label})')
            return False, float('nan'), False
        r = res.result
        jaw = r.state.position[0] if r.state.position else float('nan')
        self.get_logger().info(
            f'gripper [{label}] target={pos:.3f} jaw={jaw:.3f} '
            f'stalled={r.stalled} reached={r.reached_goal}')
        return True, jaw, r.stalled

    # ------------------------------------------------------------ navigation
    def nav_go(self, x: float, y: float, yaw: float, label: str) -> bool:
        if not self.nav.wait_for_server(timeout_sec=30.0):
            self.get_logger().error('Nav2 not available')
            return False
        self.disturbance = False
        self.min_front = float('inf')

        goal = NavigateToPose.Goal()
        pose = PoseStamped()
        pose.header.frame_id = 'map'
        pose.header.stamp = self.get_clock().now().to_msg()
        pose.pose.position.x = x
        pose.pose.position.y = y
        pose.pose.orientation.z = math.sin(yaw / 2.0)
        pose.pose.orientation.w = math.cos(yaw / 2.0)
        goal.pose = pose
        self.get_logger().info(f'Nav2 [{label}] -> ({x:.2f}, {y:.2f})')

        fut = self.nav.send_goal_async(goal)
        rclpy.spin_until_future_complete(self, fut, timeout_sec=20.0)
        gh = fut.result()
        if gh is None or not gh.accepted:
            self.get_logger().error(f'goal rejected ({label})')
            return False

        rf = gh.get_result_async()
        done = False
        rf.add_done_callback(lambda _: None)
        last = 0.0
        while not done and rclpy.ok():
            rclpy.spin_once(self, timeout_sec=0.2)
            if rf.done():
                done = True
                break
            now = time.time()
            if now - last > 3.0:
                last = now
                d = self.min_front
                self.get_logger().info(
                    f'  [{label}] en route... nearest ahead: '
                    f'{"none" if d == float("inf") else f"{d:.2f} m"}')
        status = rf.result().status if rf.done() else -1
        if status == 4:
            self.get_logger().info(
                f'ARRIVED [{label}]'
                + (' - disturbance detected and re-routed around it!'
                   if self.disturbance else ' (clean path)'))
            return True
        self.get_logger().error(f'Nav2 failed [{label}] status={status}')
        return False

    # ------------------------------------------------------------ alignment
    def align(self, box) -> bool:
        """Closed-loop on ground truth: put the box at (D_GRASP, Y_OFF) in
        the robot frame. AMCL is ~7 cm off; this gets us to ~5 mm."""
        bx, by = box
        self.get_logger().info(
            'aligning on ground truth (box must sit '
            f'{D_GRASP} m ahead, {Y_OFF} m left)...')
        last_src = ''
        for _ in range(400):                      # ~80 s budget
            robot = self.gt_pose('robohand', timeout=3.0, max_age=2.0)
            if robot is None:
                break
            rx, ry, ryaw = robot
            if self.gt_via != last_src:
                last_src = self.gt_via
                self.get_logger().info(f'  GT source: {last_src}')

            dx, dy = bx - rx, by - ry
            c, s = math.cos(ryaw), math.sin(ryaw)
            fx = c * dx + s * dy          # box ahead (+) / behind (-)
            fy = -s * dx + c * dy          # box left (+) / right (-)
            ex, ey = fx - D_GRASP, fy - Y_OFF
            if abs(ex) < 0.008 and abs(ey) < 0.008:
                self._stop()
                self.get_logger().info(
                    f'aligned: box at ({fx:.3f}, {fy:+.3f}) m in robot frame '
                    f'(err {math.hypot(ex, ey) * 1000:.1f} mm)')
                return True

            # desired yaw faces slightly right of the box so the box ends
            # up Y_OFF to the left of the gripper centreline
            psi = math.atan2(dy, dx) - math.atan2(Y_OFF, D_GRASP)
            yaw_err = wrap(psi - ryaw)

            msg = TwistStamped()
            msg.header.stamp = self.get_clock().now().to_msg()
            if abs(yaw_err) > 0.06:
                msg.twist.angular.z = max(-0.35, min(0.35, 1.8 * yaw_err))
            else:
                msg.twist.linear.x = max(-0.12, min(0.12, 1.2 * ex))
                msg.twist.angular.z = max(-0.30, min(0.30, 1.5 * yaw_err))
            self.cmd_pub.publish(msg)
            rclpy.spin_once(self, timeout_sec=0.2)
        self._stop()
        self.get_logger().error('alignment timed out')
        return False

    def _stop(self):
        for _ in range(3):
            msg = TwistStamped()
            msg.header.stamp = self.get_clock().now().to_msg()
            self.cmd_pub.publish(msg)
            rclpy.spin_once(self, timeout_sec=0.1)

    def gz_setpose(self, name: str, x: float, y: float, z: float,
                   yaw: float = 0.0) -> bool:
        """Teleport any Gazebo entity (also used for the robot)."""
        qz, qw = math.sin(yaw / 2.0), math.cos(yaw / 2.0)
        req = (f'name: "{name}" position {{ x: {x} y: {y} z: {z} }} '
               f'orientation {{ z: {qz} w: {qw} }}')
        try:
            out = subprocess.run(
                ['bash', '-c',
                 'timeout 8 gz service -s /world/robohand_warehouse/set_pose '
                 '--reqtype gz.msgs.Pose --reptype gz.msgs.Boolean '
                 f'--timeout 3000 --req \'{req}\''],
                capture_output=True, text=True, timeout=12).stdout
        except Exception as e:
            self.get_logger().error(f'setpose exception: {e}')
            return False
        ok = 'data: true' in out or out.strip().endswith('true')
        self.get_logger().info(f'setpose {name} -> ({x}, {y}, z={z}) '
                               f'{out.strip() or "(no reply)"}')
        time.sleep(0.5)
        return ok

    def teleport(self, x: float, y: float, yaw: float) -> bool:
        """Instantly move the robot (grasp-test mode: skips Nav2)."""
        ok = self.gz_setpose('robohand', x, y, 0.0, yaw)
        time.sleep(1.0)                 # let physics settle
        self._stop()                    # zero any stale cmd_vel
        return ok

    # ------------------------------------------------------------ sequences
    def pick(self) -> bool:
        self.get_logger().info('--- PICK: open -> pre-grasp -> descend -> close')

        def blabel(tag):
            b = self.gt_full('pick_target')
            if b:
                self.get_logger().info(
                    f'  box world {tag}: ({b[0]:.4f}, {b[1]:.4f}) '
                    f'z={b[2]:.3f} yaw={b[3]:.3f}')

        blabel('before open')
        if not self.gripper_move(GRIP_OPEN, 'open')[0]:
            return False
        blabel('after open')
        if not self.arm_move(T_pre(), 'pre-grasp'):
            return False
        blabel('after pre-grasp')
        if not self.arm_move(T_ground(), 'descend'):
            return False
        blabel('after descend')
        rel = self._box_rel_robot()
        if rel:
            self.get_logger().info(
                f'  box rel after descend: ({rel[0]:+.3f}, {rel[1]:+.3f}, '
                f'z={rel[2]:.3f})  [want (0.454, +0.0575, 0.030)]')
        ok, jaw, stalled = self.gripper_move(GRIP_SQUEEZE, 'squeeze')
        if not ok:
            return False
        if not (stalled and jaw > GRIP_GRABBED_MIN):
            self.get_logger().error(
                f'GRASP FAILED - jaw ended at {jaw:.3f} m '
                f'(box is 0.06 m; >{GRIP_GRABBED_MIN} means it is held)')
            return False
        self.get_logger().info(f'box gripped (jaw {jaw:.3f} m)')

        self.get_logger().info('--- PICK: lift -> swing over cargo deck')
        if not self.arm_move(T_lift(), 'lift'):
            return False
        box = self.gt_full('pick_target')
        if box:
            self.get_logger().info(
                f'  GT box z={box[2]:.2f} m (floor=0.03, deck=0.29) '
                '-> held in the jaws')
        if not self.arm_move(T_deck_pre(), 'swing to deck'):
            return False
        if not self.arm_move(T_deck_grasp(), 'lower onto deck'):
            return False
        if not self.gripper_move(GRIP_OPEN, 'release on deck')[0]:
            return False
        if not self.arm_move(T_deck_pre(), 'raise'):
            return False
        if not self.arm_move(HOME, 'stow'):
            return False

        rel = self._box_rel_robot()
        if rel is None:
            self.get_logger().error('box lost after placement')
            return False
        rx, ry, rz = rel
        if rz < 0.20 or rz > 0.40 or abs(rx + 0.03) > 0.15:
            self.get_logger().error(
                f'box NOT on the deck (rel=({rx:+.2f}, {ry:+.2f}, z={rz:.2f}))')
            return False
        self.get_logger().info(
            f'box resting on the cargo deck (rel ({rx:+.2f}, {ry:+.2f}), '
            f'z={rz:.2f} m)')
        return True

    def unload(self) -> bool:
        self.get_logger().info('--- UNLOAD: reach the deck -> grasp')
        if not self.gripper_move(GRIP_OPEN, 'open')[0]:
            return False
        if not self.arm_move(T_deck_pre(), 'above deck'):
            return False
        if not self.arm_move(T_deck_grasp(), 'descend on deck box'):
            return False
        ok, jaw, stalled = self.gripper_move(GRIP_SQUEEZE, 'squeeze')
        if not ok:
            return False
        if not (stalled and jaw > GRIP_GRABBED_MIN):
            self.get_logger().error(
                f'unload grasp FAILED (jaw {jaw:.3f} m)')
            return False
        self.get_logger().info(f'box re-gripped (jaw {jaw:.3f} m)')

        if not self.arm_move(T_deck_pre(), 'lift off deck'):
            return False
        if not self.arm_move(T_lift(), 'swing forward'):
            return False
        if not self.arm_move(T_ground(), 'lower to floor'):
            return False
        if not self.gripper_move(GRIP_OPEN, 'release on floor')[0]:
            return False
        if not self.arm_move(HOME, 'stow'):
            return False
        return True

    # ------------------------------------------------------------ helpers
    def _on_mode(self, msg: String):
        self.current_mode = (msg.data or '').strip().lower()

    def set_mode(self, mode: str, timeout: float = 6.0) -> bool:
        """Ask the mode supervisor for `mode` and keep asking until the
        latched /robot_mode confirms it. A one-shot publish at node start
        can be silently lost: a fresh publisher may still be racing DDS
        discovery, and mode_manager would never see the request — which
        would leave the remotes unlocked while the mission drives."""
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

    def _box_rel_robot(self):
        """(dx, dy, dz) of the box in the robot frame, or None."""
        b = self.gt_full('pick_target', timeout=3.0)
        r = self.gt_full('robohand', timeout=3.0)
        if b is None or r is None:
            return None
        bx, by, bz, byaw = b
        rx, ry, ryaw = r[0], r[1], r[3]
        dx, dy = bx - rx, by - ry
        c, s = math.cos(ryaw), math.sin(ryaw)
        return (c * dx + s * dy, -s * dx + c * dy, bz)


def main():
    parser = argparse.ArgumentParser(
        description='drive to the object at B, pick it, carry it to C, '
                    'place it there (pick point B, drop point C)')
    parser.add_argument('x', type=float, nargs='?', default=3.0,
                        help='C: place point x (default 3.0)')
    parser.add_argument('y', type=float, nargs='?', default=-2.0,
                        help='C: place point y (default -2.0)')
    parser.add_argument('--pick', type=float, nargs=2, default=list(BOX),
                        metavar=('BX', 'BY'),
                        help='B: object/pick point (default 1.5 -1.0)')
    parser.add_argument('--grasp-test', action='store_true',
                        help='skip Nav2: teleport in front of the box, '
                             'align + pick + load the deck only')
    # ROS args (`ros2 run ... --ros-args -p use_sim_time:=true`) must not
    # reach argparse: it would swallow "use_sim_time:=true" as the yaw
    # value. Cut everything from --ros-args on; rclpy.init() still sees the
    # full sys.argv and strips the ROS part itself.
    argv = sys.argv[1:]
    if '--ros-args' in argv:
        argv = argv[:argv.index('--ros-args')]
    args = parser.parse_args(argv)

    rclpy.init()
    m = Mission()
    ok = False
    box = (float(args.pick[0]), float(args.pick[1]))
    approach = (box[0] + D_GRASP, box[1], math.pi)   # 0.454 m east, facing it
    try:
        if not m.set_mode('auto'):
            raise SystemExit('could not claim AUTO mode — mission aborted')
        print(f'\n  DEMO: pick the object at B ({box[0]:.2f}, {box[1]:.2f}) '
              f'-> place it at C ({args.x:.2f}, {args.y:.2f})\n')
        # 0. known arm state
        m.arm_move(HOME, 'stow at start')
        m.gripper_move(GRIP_OPEN, 'open at start')
        # Reset the box AFTER stow+open (a previous run can leave the closed
        # fingers at grasp height; teleporting the box onto them makes
        # Gazebo's solver eject it). Deterministic start for the demo.
        m.gz_setpose('pick_target', box[0], box[1], 0.03, 0.0)

        # 1-2. approach + align
        if args.grasp_test:
            ax, ay, ayaw = approach
            if not m.teleport(ax, ay, ayaw):
                raise SystemExit('teleport failed')
        else:
            ax, ay, ayaw = approach
            if not m.nav_go(ax, ay, ayaw, 'approach to B'):
                raise SystemExit('approach nav failed')
        if not m.align(box):
            raise SystemExit('alignment failed')

        # 3-4. pick and load the deck
        if not m.pick():
            raise SystemExit('pick failed')

        if args.grasp_test:
            b = m.gt_full('pick_target')
            r = m.gt_pose('robohand')
            print()
            print(f'  box GT ({b[0]:.3f}, {b[1]:.3f}, z={b[2]:.3f}) '
                  f'robot GT ({r[0]:.3f}, {r[1]:.3f})')
            ok = b is not None and 0.20 < b[2] < 0.40
            print('\nGRASP TEST ' + ('PASSED - box picked and placed on the '
                  'cargo deck!' if ok else 'FAILED'))
            raise SystemExit(0 if ok else 'grasp-test verify failed')

        # 5. carry to C (roadblock detour expected)
        if not m.nav_go(args.x, args.y, 0.0, 'carry to C'):
            raise SystemExit('carry nav failed')

        # 6. unload
        if not m.unload():
            raise SystemExit('unload failed')

        # 7. verify
        r = m.gt_pose('robohand')
        b = m.gt_full('pick_target')
        if r is None or b is None:
            raise SystemExit('verification: no ground truth')
        rerr = math.hypot(r[0] - args.x, r[1] - args.y)
        berr = math.hypot(b[0] - args.x, b[1] - args.y)
        on_floor = b[2] < 0.10
        print()
        print(f'  robot GT ({r[0]:.2f}, {r[1]:.2f}) vs C '
              f'({args.x:.1f}, {args.y:.1f})  -> err {rerr:.2f} m')
        print(f'  box   GT ({b[0]:.2f}, {b[1]:.2f})  -> {berr:.2f} m from C, '
              f'z={b[2]:.2f} m ({"on the floor" if on_floor else "NOT on floor"})')
        print(f'  disturbance reported during carry: {m.disturbance}')
        ok = rerr < 0.5 and berr < 0.8 and on_floor
        if ok:
            print('\nMISSION COMPLETE - object picked, carried around the '
                  'disturbance and delivered!')
        else:
            print('\nMISSION INCOMPLETE - see verification numbers above')
    except SystemExit as e:
        if e.code not in (0, None):
            print(f'\nMISSION FAILED: {e.code}')
    finally:
        m.set_mode('manual')     # hand the robot back to the remote
        m.destroy_node()
        rclpy.shutdown()
    sys.exit(0 if ok else 1)


if __name__ == '__main__':
    main()
