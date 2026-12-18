#!/usr/bin/env python3
"""RoboHand preview — a zero-dependency top-down simulation of the robot.

Simulates: differential-drive base, 360-degree LiDAR raycasting,
obstacle avoidance, and the parallel gripper.

Controls:
    W / S      forward / backward
    A / D      turn left / right
    SPACE      open / close gripper
    R          reset robot
    ESC        quit

Run:  python preview/robohand_preview.py
"""

import math
import sys
import time
import tkinter as tk

# ----------------------------- world definition -----------------------------
WORLD_W, WORLD_H = 800, 600           # pixels
SCALE = 50.0                          # pixels per meter

OBSTACLES = [                         # (x, y, w, h) in meters, world-centered
    (-2.5, -2.0, 1.0, 1.0),
    (1.5, 1.8, 1.2, 0.8),
    (3.9, -3.0, 0.7, 0.7),            # moved clear of the B goal at (3, -2)
    (-1.0, 2.5, 2.0, 0.6),
    (0.5, -0.5, 0.7, 0.7),
]

ROBOT_LEN, ROBOT_WID = 0.55, 0.45
WHEEL_SEP, WHEEL_RAD = 0.50, 0.08
LIDAR_RANGE = 6.0                     # meters
N_RAYS = 72

GRIPPER_LEN, JAW_MAX = 0.18, 0.04     # meters

BODY_R = 0.30                         # robot collision radius (m)
REPEL_RANGE = 1.6                     # obstacles inside this push the robot away
REPULSE_CAP = 2.0                     # max magnitude of the repulsion vector


def world_to_screen(x, y):
    return WORLD_W / 2 + x * SCALE, WORLD_H / 2 - y * SCALE


def screen_to_world(sx, sy):
    return (sx - WORLD_W / 2) / SCALE, (WORLD_H / 2 - sy) / SCALE


# ------------------------------- robot state --------------------------------
class Robot:
    def __init__(self):
        self.reset()

    def reset(self):
        self.x, self.y, self.theta = -3.0, 0.0, 0.0
        self.v, self.omega = 0.0, 0.0
        self.jaw = JAW_MAX              # current jaw opening (m per side)
        self.jaw_target = JAW_MAX
        self.auto = True                # autonomous avoidance mode
        self.cargo = False              # an object loaded on the back deck
        self.goal = None                # chosen destination B (x, y)
        self.start_pose = None          # where the mission began (A)
        self.reached = False
        self.follow_dir = None          # obstacle-following detour: +1 left, -1 right
        self.follow_ticks = 0
        self.last_follow_dir = None     # remembered detour side (prevents zig-zag)
        self.block_c = None             # estimated center of the blocking obstacle

    def step(self, dt, keys):
        # --- manual override via WASD ---
        manual = False
        if keys.get('w'):
            self.v, manual = 0.5, True
        if keys.get('s'):
            self.v, manual = -0.3, True
        if keys.get('a'):
            self.omega, manual = 1.2, True
        if keys.get('d'):
            self.omega, manual = -1.2, True
        if manual:
            self.auto = False
        elif self.auto:
            self.v, self.omega = self.navigate()

        # integrate with body collision: circle vs crates vs walls
        nx = self.x + self.v * math.cos(self.theta) * dt
        ny = self.y + self.v * math.sin(self.theta) * dt
        nx, ny, hit = resolve_collision(nx, ny)
        if hit:
            self.v = 0.0                # blocked — guidance re-aims next tick
        self.x, self.y = nx, ny
        self.theta += self.omega * dt

        # gripper easing toward target
        self.jaw += max(-dt * 0.1, min(dt * 0.1, self.jaw_target - self.jaw))

    def scan(self):
        """Return list of (angle, distance) LiDAR returns."""
        hits = []
        for i in range(N_RAYS):
            a = self.theta + (i / N_RAYS) * 2 * math.pi - math.pi
            d = cast_ray(self.x, self.y, a, LIDAR_RANGE)
            hits.append((a, d))
        return hits

    def navigate(self):
        """Drive to the chosen goal B; detour around disturbances en route.
        Stays fully parked when no goal is set, and stops on arrival."""
        if self.goal is None:
            return self.guidance(None)

        gx, gy = self.goal
        dist = math.hypot(gx - self.x, gy - self.y)
        if dist < 0.15:
            self.reached = True
            return 0.0, 0.0
        self.reached = False
        return self.guidance((gx, gy))

    def avoidance(self):
        return self.guidance(None)

    def guidance(self, goal):
        """Bug-style navigation.

        REST  : no destination given -> stay parked.
        SEEK  : drive at the target, slowing near whatever is ahead.
        FOLLOW: ONLY when the straight line to the target is blocked by
                something close — orbit the obstacle at ~0.7 m until the
                line opens, then drive straight through the gap.
        """
        if goal is None:
            return 0.0, 0.0            # rest until a destination is chosen

        dist_g = math.hypot(goal[0] - self.x, goal[1] - self.y)
        target_ang = math.atan2(goal[1] - self.y, goal[0] - self.x)
        line_d = cast_ray(self.x, self.y, target_ang, LIDAR_RANGE)
        line_blocked = line_d < dist_g - 0.10

        hits = self.scan()
        front = [(a, d) for a, d in hits
                 if abs(angle_diff(a, self.theta)) < math.pi / 3]
        if front:
            nearest_front_a, nearest_front = min(front, key=lambda t: t[1])
        else:
            nearest_front_a, nearest_front = self.theta, LIDAR_RANGE

        # ---------------- FOLLOW: orbit the blocking obstacle ----------------
        if self.follow_dir is not None:
            self.follow_ticks += 1
            exit_clear = min(dist_g, 3.0) - 0.05   # bounded lookahead

            if line_d >= exit_clear and self.follow_ticks > 15:
                self.last_follow_dir = self.follow_dir
                self.follow_dir = None   # gap found -> straight at the goal
                self.block_c = None
            else:
                if self.follow_ticks > 3600:      # stuck orbiting: switch side
                    self.follow_dir = -self.follow_dir
                    self.follow_ticks = 0

                # --- locate the blocker: centroid of rays near the goal ray ---
                cands = [(a, d) for a, d in hits
                         if abs(angle_diff(a, target_ang)) < 0.8
                         and d <= line_d + 0.35]
                if cands:
                    px = sum(self.x + d * math.cos(a) for a, d in cands) / len(cands)
                    py = sum(self.y + d * math.sin(a) for a, d in cands) / len(cands)
                    if (self.block_c is None
                            or math.hypot(px - self.block_c[0],
                                          py - self.block_c[1]) < 1.5):
                        self.block_c = (px, py)
                if self.block_c is None:
                    self.block_c = (self.x + line_d * math.cos(target_ang),
                                    self.y + line_d * math.sin(target_ang))

                bc = math.atan2(self.block_c[1] - self.y,
                                self.block_c[0] - self.x)
                dist_c = math.hypot(self.block_c[0] - self.x,
                                    self.block_c[1] - self.y)
                o = -self.follow_dir              # side the blocker sits on
                rel = angle_diff(bc, self.theta)

                if nearest_front < 0.4:
                    # too close: back out, nose turning AWAY from it
                    return -0.25, (-1.0 if rel > 0 else 1.0)

                # CLOSED-LOOP orbit: hold the blocker at ~90 deg on side o,
                # cutting inward when far away, swinging out when too close
                if dist_c > 1.0:
                    lead = -o * math.radians(25)
                elif dist_c < 0.55:
                    lead = o * math.radians(20)
                else:
                    lead = 0.0
                desired_rel = o * math.pi / 2 + lead
                turn = clamp(2.2 * angle_diff(rel, desired_rel), -1.4, 1.4)

                # tangential motion — this is what actually carries us
                # around the obstacle instead of standing still
                if dist_c > 1.2:
                    speed = 0.35
                elif dist_c < 0.5:
                    speed = 0.10
                else:
                    speed = 0.27
                if nearest_front < 0.6 and speed > 0.10:
                    speed = 0.10           # careful near anything ahead
                return speed, turn

        # ---------------- SEEK: drive at the target ----------------
        # Follow ONLY when the target line itself is blocked by something
        # close (line_d < 1.5 m) and we are already facing the target.
        # An obstacle off to the side, or far away, does not interrupt the
        # straight run — no pointless rotation.
        if (line_blocked and line_d < 1.5
                and abs(angle_diff(target_ang, self.theta)) < math.pi / 3):
            left_d = cast_ray(self.x, self.y, self.theta + math.pi / 2, LIDAR_RANGE)
            right_d = cast_ray(self.x, self.y, self.theta - math.pi / 2, LIDAR_RANGE)
            # keep the same detour side if it is still open (no zig-zag)
            if self.last_follow_dir == 1 and left_d >= 0.5:
                self.follow_dir = 1
            elif self.last_follow_dir == -1 and right_d >= 0.5:
                self.follow_dir = -1
            else:
                self.follow_dir = 1 if left_d >= right_d else -1
            self.follow_ticks = 0
            speed = 0.25 if nearest_front > 0.55 else -0.2
            return speed, clamp(angle_diff(target_ang, self.theta) * 1.5, -1.4, 1.4)

        err = angle_diff(target_ang, self.theta)
        turn = clamp(err * 2.5, -1.5, 1.5)
        speed = 0.5 * clamp((nearest_front - 0.4) / 1.0, 0.15, 1.0)
        if abs(err) > 1.0:
            speed *= 0.4                # pivot more, drive less
        return speed, turn


def angle_diff(a, b):
    d = (a - b + math.pi) % (2 * math.pi) - math.pi
    return d


def clamp(v, lo, hi):
    return max(lo, min(hi, v))


def resolve_collision(x, y):
    """Push a circle of radius BODY_R out of every crate and the walls.
    Returns (new_x, new_y, hit)."""
    hit = False
    for ox, oy, w, h in OBSTACLES:
        # closest point on the rect to the circle center
        cx = clamp(x, ox - w / 2, ox + w / 2)
        cy = clamp(y, oy - h / 2, oy + h / 2)
        dx, dy = x - cx, y - cy
        d2 = dx * dx + dy * dy
        if d2 < BODY_R * BODY_R:
            hit = True
            d = math.sqrt(d2)
            if d < 1e-9:
                # center inside the rect: eject through the nearest face
                pens = [
                    (x - (ox - w / 2), (-1, 0)),   # pushed out left
                    ((ox + w / 2) - x, (1, 0)),    # pushed out right
                    (y - (oy - h / 2), (0, -1)),   # pushed out bottom
                    ((oy + h / 2) - y, (0, 1)),    # pushed out top
                ]
                pen, (ex, ey) = min(pens, key=lambda t: t[0])
                x, y = cx + ex * (pen + BODY_R), cy + ey * (pen + BODY_R)
            else:
                x, y = cx + dx / d * BODY_R, cy + dy / d * BODY_R
    # room walls
    wx = clamp(x, -4.5 + BODY_R, 4.5 - BODY_R)
    wy = clamp(y, -3.5 + BODY_R, 3.5 - BODY_R)
    if wx != x or wy != y:
        hit = True
        x, y = wx, wy
    return x, y, hit


def cast_ray(x, y, angle, max_dist):
    """Raycast against rectangular obstacles (axis-aligned) using the slab method."""
    dx, dy = math.cos(angle), math.sin(angle)
    best = max_dist
    for ox, oy, w, h in OBSTACLES:
        x0, x1 = ox - w / 2, ox + w / 2
        y0, y1 = oy - h / 2, oy + h / 2
        tmin, tmax = 0.0, max_dist
        hit = True
        for origin, lo, hi, dirn in ((x, x0, x1, dx), (y, y0, y1, dy)):
            if abs(dirn) < 1e-9:
                if origin < lo or origin > hi:
                    hit = False
                    break
            else:
                t_near = (lo - origin) / dirn
                t_far = (hi - origin) / dirn
                if t_near > t_far:
                    t_near, t_far = t_far, t_near
                tmin = max(tmin, t_near)
                tmax = min(tmax, t_far)
                if tmin > tmax:
                    hit = False
                    break
        if hit and tmin < best:
            best = tmin
    # world bounds as walls
    for bound, axis in ((-4.5, 'x'), (4.5, 'x'), (-3.5, 'y'), (3.5, 'y')):
        if axis == 'x' and abs(dx) > 1e-9:
            t = (bound - x) / dx
            if 0 < t < best and 0 <= y + dy * t <= 3.5:
                best = t
        if axis == 'y' and abs(dy) > 1e-9:
            t = (bound - y) / dy
            if 0 < t < best and -4.5 <= x + dx * t <= 4.5:
                best = t
    return best


# --------------------------------- drawing ----------------------------------
class App:
    def __init__(self, root):
        self.root = root
        root.title('RoboHand — LiDAR mobile robot preview')
        root.resizable(False, False)

        self.canvas = tk.Canvas(root, width=WORLD_W, height=WORLD_H + 40,
                                bg='#101418', highlightthickness=0)
        self.canvas.pack()

        self.robot = Robot()
        self.keys = {}
        self.last_t = None
        self.scan = []

        root.bind('<KeyPress>', self.on_press)
        root.bind('<KeyRelease>', self.on_release)
        root.bind('<Button-1>', self.on_click)   # click map to set destination B

        self.tick()

    def on_click(self, event):
        wx, wy = screen_to_world(event.x, event.y)
        # ignore clicks outside the room or on top of the HUD strip
        if abs(wx) > 4.5 or abs(wy) > 3.5:
            return
        self.robot.start_pose = (self.robot.x, self.robot.y)
        self.robot.goal = (wx, wy)
        self.robot.reached = False
        self.robot.auto = True
        self.keys.clear()

    def on_press(self, e):
        k = e.keysym.lower()
        if k == 'escape':
            self.root.destroy()
        elif k == 'space':
            self.robot.jaw_target = (0.0 if self.robot.jaw_target > 0.01 else JAW_MAX)
        elif k == 'r':
            self.robot.reset()
        elif k == 't':
            self.robot.cargo = not self.robot.cargo
        elif k in ('w', 'a', 's', 'd'):
            self.keys[k] = True

    def on_release(self, e):
        self.keys.pop(e.keysym.lower(), None)

    def tick(self):
        t = time.monotonic()
        dt = 0.033 if self.last_t is None else min(0.1, t - self.last_t)
        self.last_t = t

        self.robot.step(dt, self.keys)
        self.scan = self.robot.scan()
        self.draw()
        self.root.after(33, self.tick)

    def draw(self):
        c = self.canvas
        c.delete('all')

        # room
        x0, y0 = world_to_screen(-4.5, 3.5)
        x1, y1 = world_to_screen(4.5, -3.5)
        c.create_rectangle(x0, y0, x1, y1, outline='#3a4654', width=2)

        # obstacles
        for ox, oy, w, h in OBSTACLES:
            sx, sy = world_to_screen(ox - w / 2, oy + h / 2)
            c.create_rectangle(sx, sy, sx + w * SCALE, sy + h * SCALE,
                               fill='#4a5568', outline='#6b7a90')

        # LiDAR rays
        for a, d in self.scan:
            hx = self.robot.x + math.cos(a) * d
            hy = self.robot.y + math.sin(a) * d
            sx, sy = world_to_screen(self.robot.x, self.robot.y)
            ex, ey = world_to_screen(hx, hy)
            near = d < 1.2
            c.create_line(sx, sy, ex, ey,
                          fill='#ff5555' if near else '#2ecc71',
                          width=1)

        # mission markers: A (start) -> B (chosen destination)
        r = self.robot
        if r.start_pose and r.goal:
            ax, ay = world_to_screen(*r.start_pose)
            bx, by = world_to_screen(*r.goal)
            c.create_line(ax, ay, bx, by, fill='#fbbf24', width=2, dash=(5, 4))
            c.create_oval(ax - 7, ay - 7, ax + 7, ay + 7,
                          outline='#22c55e', width=3)
            c.create_text(ax, ay - 14, text='A', fill='#22c55e',
                          font=('Consolas', 12, 'bold'))
            c.create_oval(bx - 7, by - 7, bx + 7, by + 7,
                          outline='#ef4444', width=3)
            c.create_text(bx, by - 14, text='B', fill='#ef4444',
                          font=('Consolas', 12, 'bold'))

        self.draw_robot()

        # HUD
        mode = 'AUTO avoidance' if self.robot.auto else 'MANUAL (WASD)'
        if self.robot.goal:
            mode = ('ARRIVED at B ✓' if self.robot.reached
                    else 'AUTO → B (detouring if blocked)')
        c.create_text(10, WORLD_H + 10, anchor='nw', fill='#cbd5e1',
                      font=('Consolas', 11),
                      text=f'{mode}  |  pos=({self.robot.x:+.1f}, {self.robot.y:+.1f}) m'
                           f'  heading={math.degrees(self.robot.theta):+.0f} deg'
                           f'  gripper={"OPEN" if self.robot.jaw_target > 0.01 else "CLOSED"}'
                           f'  cargo={"LOADED" if self.robot.cargo else "empty"}')
        c.create_text(10, WORLD_H + 26, anchor='nw', fill='#64748b',
                      font=('Consolas', 10),
                      text='CLICK map = set destination B | WASD manual | SPACE gripper'
                           ' | T cargo | R reset | ESC quit')

    def draw_robot(self):
        c = self.canvas
        r = self.robot
        th = r.theta

        def pt(lx, ly):
            # robot-local -> world
            wx = r.x + lx * math.cos(th) - ly * math.sin(th)
            wy = r.y + lx * math.sin(th) + ly * math.cos(th)
            return world_to_screen(wx, wy)

        # body
        L, W = ROBOT_LEN / 2, ROBOT_WID / 2
        corners = [pt(L, W), pt(L, -W), pt(-L, -W), pt(-L, W)]
        flat = [c for p in corners for c in p]
        c.create_polygon(*flat, fill='#2563eb', outline='#60a5fa', width=2)

        # cargo deck on the back (plate + rails), spans x -0.16..+0.10, y +-0.19
        deck = [pt(0.10, 0.19), pt(0.10, -0.19), pt(-0.16, -0.19), pt(-0.16, 0.19)]
        dflat = [v for p in deck for v in p]
        c.create_polygon(*dflat, fill='#94a3b8', outline='#cbd5e1', width=1)
        # carried object, if loaded
        if r.cargo:
            box = [pt(0.05, 0.13), pt(0.05, -0.13), pt(-0.11, -0.13), pt(-0.11, 0.13)]
            bflat = [v for p in box for v in p]
            c.create_polygon(*bflat, fill='#ef4444', outline='#fca5a5', width=2)

        # wheels
        for ly in (WHEEL_SEP / 2, -WHEEL_SEP / 2):
            a = pt(-0.05, ly)
            b = pt(0.05, ly)
            c.create_line(*a, *b, fill='#0f172a', width=6)

        # direction arrow
        nose = pt(L + 0.10, 0)
        center = pt(L, 0)
        c.create_line(*center, *nose, fill='#f8fafc', width=3)

        # gripper at the front: base + two jaws
        base_a = pt(L + 0.02, -0.05)
        base_b = pt(L + 0.02, 0.05)
        c.create_line(*base_a, *base_b, fill='#94a3b8', width=4)
        jaw = r.jaw
        for sign in (1, -1):
            inner = pt(L + 0.04, sign * 0.03)
            tip = pt(L + GRIPPER_LEN, sign * (0.03 + jaw))
            c.create_line(*inner, *tip, fill='#e2e8f0', width=4)

        # LiDAR unit on the mast (drawn at rear-top)
        lx, ly = pt(-ROBOT_LEN / 2 + 0.08, 0)
        c.create_oval(lx - 5, ly - 5, lx + 5, ly + 5, fill='#14b8a6', outline='#99f6e4')


def main():
    root = tk.Tk()
    App(root)
    root.mainloop()


if __name__ == '__main__':
    main()
