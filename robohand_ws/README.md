# RoboHand — LiDAR-based Mobile Robot with Parallel Gripper

A ROS 2 workspace for a differential-drive mobile robot that navigates with a
2D LiDAR and manipulates objects with a 3-DOF arm + parallel gripper.

```
robohand_ws/
├── src/
│   ├── robohand_description/   # URDF/xacro (base + LiDAR + arm + gripper)
│   ├── robohand_gazebo/        # Gazebo world, simulation launch, controllers
│   ├── robohand_navigation/    # SLAM + Nav2 configuration
│   └── robohand_control/       # Gripper/arm example action clients
└── preview/                    # Standalone Python preview (no ROS needed)
```

## 1. Quick preview (no ROS, no install, runs today)

```powershell
python preview\robohand_preview.py
```

Shows the robot avoiding obstacles with simulated LiDAR rays.
**WASD** = manual drive, **Space** = open/close gripper, **T** = load/unload cargo, **R** = reset.

## 2. Install ROS 2 (when you have data)

Ubuntu 26.04 may need the current ROS 2 distro; on 24.04 use Jazzy.
Follow the official guide: https://docs.ros.org/en/jazzy/Installation.html

Then Gazebo + Nav2 + ros_gz:

```bash
sudo apt update
sudo apt install -y ros-$ROS_DISTRO-ros-gz ros-$ROS_DISTRO-nav2-bringup \
  ros-$ROS_DISTRO-slam-toolbox ros-$ROS_DISTRO-ros2-control \
  ros-$ROS_DISTRO-ros2-controllers ros-$ROS_DISTRO-gz-ros2-control \
  ros-$ROS_DISTRO-joint-state-publisher-gui ros-$ROS_DISTRO-xacro \
  ros-$ROS_DISTRO-robot-localization
```

## 3. Build

```bash
cd ~/robohand_ws          # copy this folder into WSL first
colcon build --symlink-install
source install/setup.bash
```

## 4. Run

**Simulation only:**
```bash
ros2 launch robohand_gazebo sim.launch.py
```

**Simulation + SLAM + navigation:**
```bash
# terminal 1
ros2 launch robohand_gazebo sim.launch.py
# terminal 2 (teleop, drive around to build a map)
sudo apt install ros-$ROS_DISTRO-teleop-twist-keyboard
ros2 run teleop_twist_keyboard teleop_twist_keyboard
# terminal 3
ros2 launch robohand_navigation slam.launch.py
```

**Navigate to a goal (after saving the map with `nav2_map_server map_saver_cli`):**
```bash
ros2 launch robohand_navigation nav.launch.py map:=/path/to/map.yaml
```

## 5. Mapping run: from start point A → destination B

This is the full "map the route, then drive it autonomously" flow.

**Terminal 1 — start the simulation:**
```bash
source install/setup.bash
ros2 launch robohand_gazebo sim.launch.py use_rviz:=true
```

**Terminal 2 — start SLAM (mapping mode):**
```bash
source install/setup.bash
ros2 launch robohand_navigation slam.launch.py
```
RViz now shows the map being built live as the robot moves.

**Terminal 3 — drive the robot along the route A → B to build the map:**
```bash
source install/setup.bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard
```
Drive from the start, past all obstacles, to the destination area and back.
Watch `/map` fill in RViz — unexplored areas stay grey/black.

**Terminal 3 — save the map once the route is fully explored:**
```bash
ros2 run nav2_map_server map_saver_cli -f ~/robohand_ws/maps/route_ab
```

**Terminal 4 — stop SLAM (Ctrl+C), then start localization + Nav2 on that map:**
```bash
source install/setup.bash
ros2 launch robohand_navigation nav.launch.py map:=$HOME/robohand_ws/maps/route_ab.yaml
```

**Now send it from A to B — pick one:**

*Option 1 — CLI (explicit coordinates):*
```bash
ros2 run robohand_control nav_goal_client.py 3.0 -2.0        # x y in map frame
ros2 run robohand_control nav_goal_client.py 3.0 -2.0 90     # + yaw in degrees
```

*Option 2 — RViz (click, no typing):*
1. Click **2D Pose Estimate**, click & drag where the robot starts (sets A)
2. Click **Nav2 Goal**, click & drag at destination B
3. The robot plans a path around obstacles and drives there

*Option 3 — re-run the route:*
```bash
ros2 run robohand_control nav_goal_client.py --here   # goal = current pose (loop)
```

> The map frame's (0,0) is wherever the robot was when SLAM started — so
> "A" is roughly the origin, and B is wherever you drove it to.

## 6. One-shot verified demos (WSL, current state)

All scripts live in `robohand_ws/scripts/` and run from Windows PowerShell:

```powershell
wsl -u varsith bash "/mnt/c/Users/Varsith.S/OneDrive/Desktop/opencode/robohand_ws/scripts/pick_demo.sh"
```

| Script | What it does | Status |
|---|---|---|
| `pick_demo.sh` | restart → sim → RC stack → Nav2 (3× bringup retry) → AMCL auto-init → **pick red box → carry on deck → A→B with roadblock detour → unload at B** | ✅ verified end-to-end |
| `dynamic_disturbance.sh` | same bringup, then A→B while the roadblock is **slid onto the path mid-run** (2.4,−1.6, not in the map) | ✅ Nav2 re-planned 2×, ARRIVED |
| `rc_web_test.sh` / `rc_drive_test.sh` / `rc_teleop_test.sh` | web API gating, dead-man stop, keyboard teleop | ✅ |
| `sim_up.sh` / `sim_down.sh` / `sync_only.sh` / `full_restart.sh` | lifecycle helpers (`sync_only` = code sync + build, no sim restart) | ✅ |
| `gz_setpose.sh name x y [z] [yaw]` / `gz_pose.sh` | teleport / read any Gazebo entity (used to reset the test box) | ✅ |

Verified mission log (from `pick_demo.sh`):

```
aligned: box at (0.452, +0.050) m in robot frame (err 8.7 mm)
gripper [squeeze] target=0.030 jaw=0.075 stalled=True   ← stall = grip detected
GT box z=0.39 -> held in the jaws
box resting on the cargo deck (rel (-0.03, -0.03), z=0.29 m)
ARRIVED ... DISTURBANCE detour ... UNLOAD ... box on floor at B
```

Grasp tuning that made it work: gripper gap 0.10 m open / stall≈0.075 =
"held" / 0.03 = miss; box centered 0.0575 m left of the arm plane (mid of
the open gap) so the descending fingers have 20 mm clearance each side;
deck swing pans π−0.059 so the released box lands on the deck center.

## 7. Manual / remote control modes

A mode supervisor owns who may drive (`mode_manager.py`):

```
/robot_mode      std_msgs/String  latched "manual"|"auto", republished 0.5 s
/robot_mode_set  std_msgs/String  any node may request a switch
```

* **manual** → keyboard teleop (`rc_teleop.py`) and the web dashboard
  (`rc_web.py`, http://localhost:8080) may publish `/diff_drive_controller/cmd_vel`.
* **auto** → missions (route_demo / pick_carry_demo) publish cmd_vel via Nav2;
  both remotes are locked out (web returns **HTTP 409** on any cmd).
* Dead-man stops: teleop 0.5 s without keys, web 0.8 s without cmds — the
  stop timer runs on the **wall clock** so it keeps working even if the sim
  pauses or dies.
* Missions publish `auto` on start and `manual` on finish, so the robot is
  always handed back to the remote (verified: the request is re-sent
  until the latched mode confirms it).

```bash
ros2 launch robohand_control rc.launch.py          # supervisor + dashboard + manip server
ros2 run robohand_control rc_teleop.py             # keyboard (needs a TTY)
curl -X POST localhost:8080/api/mode -d '{"mode":"auto"}'   # API: mode only
curl -X POST localhost:8080/api/mission -d '{}'            # API: run the demo
```

**AUTO button = the demo mission.** On the dashboard, the AUTO button
starts `pick_carry_demo` as a monitored subprocess: **drive to B → pick
the object → carry it (detouring around the roadblock) → place it at C**,
then hand the robot back to MANUAL. B and C are editable number fields
above the buttons (defaults B (1.5,−1.0) = the red cube, C (3.0,−2.0)).

* `POST /api/mission {"bx","by","cx","cy"}` — 200 on start, **409** if a
  mission is already running, 400 on bad coordinates.
* `GET /api/state` reports `mission.status` (`idle|running|done|failed`)
  plus a live phase line; the dashboard shows it under the buttons and
  locks MANUAL/AUTO while a mission runs.
* The mission claims AUTO via `set_mode()`, which **re-publishes until
  latched `/robot_mode` confirms** — a one-shot publish can be lost while
  DDS discovery is still in flight, which would leave the remotes
  unlocked while Nav2 drives (mission aborts if AUTO can't be claimed).
* Run log: `/tmp/rc_mission.log`.

**Arm & gripper in manual mode** — both remotes control the manipulator
through `/manip_cmd` (std_msgs/String), executed by `manip_server.py`
(one goal at a time, FIFO queue, refused outside manual mode):

| Command | Dashboard button | Teleop key |
|---|---|---|
| `gripper_open` / `gripper_close` | OPEN / CLOSE | `o` / `g` |
| `arm_stow` (park up, safe to drive) | PARK UP | `1` |
| `arm_hover` (10 cm above the floor box) | ABOVE BOX | `2` |
| `arm_floor` (jaws down around the box) | ONTO BOX | `3` |
| `arm_lift` (raise clear of deck rails) | RAISE UP | `4` |
| `arm_deck` (swing over the cargo deck) | OVER DECK | `5` |
| `arm_deck_grasp` (jaws around the deck box) | ON DECK | `6` |

Poses are imported from `pick_carry_demo.py`, so manual and automatic
grasps use identical joint targets. API: `POST /api/manip {"cmd":"arm_floor"}`.

Dashboard keys: arrows/WASD drive, speed +/-, `q` quit (teleop). In the
browser: hold-to-drive pad, arm/gripper buttons, live mode badge.

## 8. Dynamic-disturbance test

Same as §6 `dynamic_disturbance.sh`: mid-route, the roadblock is slid from
(0.9,−0.6) — which IS in the static map — to (2.4,−1.6), which is **not**,
so only the live obstacle layer can see it. Nav2 re-plans on the fly:

```
[WARN] DISTURBANCE on path! obstacle 0.91 m ahead - local costmap marking it
[INFO] ARRIVED at destination — disturbance detected and re-routed around it!
robot GT: (3.20, -1.77)   roadblock GT: (2.4, -1.6)
```

**Control the arm/gripper:**
```bash
ros2 run robohand_control gripper_client.py --open   # or --close
ros2 run robohand_control arm_client.py 0.5 0.3      # shoulder, elbow (rad)
```

## 9. RViz LiDAR view (exhibit — runs next to Gazebo)

Second window for demos: the live LiDAR simulation on the map, exactly
what the judges see in the reference screenshot.

```powershell
wsl -u varsith bash "/mnt/c/Users/Varsith.S/OneDrive/Desktop/opencode/robohand_ws/scripts/rviz_view.sh"
```

Opens RViz2 (WSLg window on the Windows desktop) with a top-down view:

| Element | Display | Meaning |
|---|---|---|
| green rays | `/scan` (LaserScan) | 360° LiDAR returns, live at 10 Hz |
| grey walls/boxes | `/map` | the static warehouse map |
| red/yellow blob | `/local_costmap/costmap` | obstacles seen **only** by the live LiDAR |
| yellow line | `/plan` | Nav2's current path |
| blue robot | RobotModel | URDF from `/robot_description` |
| cyan arrow + dots | `/amcl_pose`, `/particle_cloud` | localization mean + particles |
| red arrow | `/goal_pose` | active Nav2 goal |

Config: `src/robohand_description/rviz/lidar_demo.rviz`. Notes:
* launch with `QT_QPA_PLATFORM=xcb` (set in `rviz_view.sh`) — WSLg offers
  Wayland and X11; Ogre embeds via GLX, so Qt must be on X11 too.
* works while the sim runs; use **AUTO ▶** on the dashboard or
  `route_demo.py` and watch the rays bend around the roadblock while the
  red local-costmap blob and the yellow path re-plan in real time.

## Robot specs

| Subsystem    | Details                                              |
|--------------|------------------------------------------------------|
| Base         | Differential drive, 0.55 × 0.45 m, wheel r = 0.08 m  |
| LiDAR        | 360°, 10 m range, 10 Hz, mounted on a 0.35 m mast     |
| IMU          | 100 Hz gyro + accelerometer on the base (with noise)  |
| Sensor fusion| robot_localization EKF: wheel odom + IMU → /odometry/filtered |
| Arm          | 3 DOF: shoulder pan, shoulder lift, elbow            |
| Gripper      | Parallel 2-finger, 8 cm stroke, ros2_control action  |
| Cargo deck   | Railed tray on the back (0.26 × 0.38 m) — the arm swings picked objects onto it for transport |
| Nav          | slam_toolbox + Nav2 (DWB controller, NavFn planner)  |

## Mission workflow

1. **Navigate** to the object (Nav2 goal)
2. **Grasp** the red box with the parallel gripper
3. **Swing the arm back** and place the box onto the railed cargo deck
4. **Carry** it — drive to the delivery point, rails keep it from sliding off
5. **Unload** — arm picks it off the deck and sets it down
