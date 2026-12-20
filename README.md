# RoboHand 🤖

**LiDAR-guided mobile manipulator** — a differential-drive robot with a 3-DOF arm and
parallel gripper that maps a warehouse, navigates from A to B, detours around dynamic
disturbances, and picks → carries → places objects. Full **ROS 2 + Gazebo (gz-sim)**
simulation with keyboard/web remotes, a mode supervisor, Nav2 autonomous missions, an
RViz judge view, and a stand-alone 3D display model.

![status](https://img.shields.io/badge/tests-passed-brightgreen) ![ROS2](https://img.shields.io/badge/ROS%202-Lyrical-blue) ![sim](https://img.shields.io/badge/sim-Gazebo%20gz--sim-orange) ![pages](https://img.shields.io/badge/website-live-brightgreen)

**🌐 Website:** [varsith333.github.io/robohand-ros2](https://varsith333.github.io/robohand-ros2/) — project page with an interactive in-browser LiDAR demo (click to drive, obstacle detour)

## Features

- **Autonomous A→B navigation** — SLAM mapping, AMCL localization, Nav2 (DWB) planning
- **Dynamic disturbance detour** — a roadblock dropped mid-run is seen by the live LiDAR
  and the plan re-routes in real time (verified: 2 re-plans, never stuck)
- **Pick → carry → place mission** — arm picks a box at B, swings it onto the cargo deck,
  delivers to C (verified: box lands 0.22 m from target)
- **Manual remote mode** — keyboard teleop *and* a web dashboard (drive pad, arm/gripper
  buttons, AUTO mission button) with dead-man stops
- **Mode supervisor** — single `/robot_mode` topic gates every commander; manual
  commands are rejected (409) while a mission runs
- **Manual arm & gripper control** — 8 commands (park / above box / onto box / raise /
  over deck / on deck / open / close) from both remotes
- **RViz judge view** — live 360° LiDAR scan, map, costmap, and planned path next to Gazebo

## Repository layout

| Path | What it is |
|---|---|
| [`robohand_ws/`](robohand_ws/) | ROS 2 workspace — 4 packages + all demo/test scripts + [full docs](robohand_ws/README.md) |
| [`robohand_ws/src/robohand_description`](robohand_ws/src/robohand_description/) | URDF/xacro robot model, RViz configs |
| [`robohand_ws/src/robohand_gazebo`](robohand_ws/src/robohand_gazebo/) | Gazebo warehouse world, controllers, EKF |
| [`robohand_ws/src/robohand_navigation`](robohand_ws/src/robohand_navigation/) | Nav2 + SLAM parameters and launch |
| [`robohand_ws/src/robohand_control`](robohand_ws/src/robohand_control/) | Mode manager, missions, teleop, web dashboard, manip server |
| [`robohand_3d/`](robohand_3d/) | Judge-facing 3D model generator (OBJ/STL, 3 mission poses, articulated parts) |
| [`DEMO_DAY.md`](DEMO_DAY.md) | Demo-day cheat sheet: 3 commands, both demos, troubleshooting |

## Quick start

```powershell
# 1. Gazebo + Nav2 + controllers + dashboard (wait for "########## READY ##########")
wsl -u varsith bash "/mnt/c/Users/Varsith.S/OneDrive/Desktop/opencode/robohand_ws/scripts/sim_ready.sh"

# 2. RViz live-LiDAR window (appears on the Windows desktop)
wsl -u varsith bash "/mnt/c/Users/Varsith.S/OneDrive/Desktop/opencode/robohand_ws/scripts/rviz_view.sh"

# 3. Web dashboard → http://localhost:8080
```

Then either click **AUTO ▶** on the dashboard for the full pick→carry→place demo, or run
the drive-only mission:

```powershell
wsl -u varsith bash -c "source /opt/ros/lyrical/setup.bash; source ~/robohand_ws/install/setup.bash; ros2 run robohand_control route_demo.py 3.0 -2.0 --ros-args -p use_sim_time:=true"
```

Full instructions (build, mapping run, manual controls, API): **[robohand_ws/README.md](robohand_ws/README.md)**

## Verified test status

- ✅ Grasp test (0.06 m box, stall-based hold detection)
- ✅ Full pick → carry → deliver mission
- ✅ Dynamic disturbance: roadblock mid-run → Nav2 re-planned around it
- ✅ Web dashboard + keyboard teleop + manual arm/gripper controls (mode-gated)
- ✅ AUTO-button mission via `POST /api/mission` (box delivered 0.22 m from target)
- ✅ RViz judge view (live scan / map / costmap / path)

## Instant preview (no ROS needed)

```powershell
python robohand_ws/preview/robohand_preview.py
```

A zero-dependency top-down simulator (Python stdlib + tkinter): live 360° LiDAR
rays, click-to-set destination A→B, obstacle detour, parallel gripper, cargo deck.
Great as a quick opener or fallback while the full sim boots.

## 3D display model

`robohand_3d/build_model.py` generates the show model straight from the robot geometry —
no CAD needed:

```powershell
python robohand_3d/build_model.py
```

Outputs in `robohand_3d/robohand_3d/`: `robohand_home.obj` (parked), `robohand_reach.obj`
(pre-grasp), `robohand_carry.obj` (box in jaws over the deck), a universal `.stl`, and
15 per-link OBJs for building an articulated robot in RoboDK. Open any `.obj` in
Windows 3D Viewer to show the judges.

## Tech stack

ROS 2 (Lyrical) · Gazebo gz-sim · ros2_control · Nav2 (DWB) · AMCL · slam_toolbox ·
robot_localization (EKF) · rclpy · Python stdlib web dashboard — all inside WSL2 on Windows.
