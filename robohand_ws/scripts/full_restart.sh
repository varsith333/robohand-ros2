#!/bin/bash
# Full restart after URDF traction fix: kill nav+sim, sync, build, relaunch both.
set -e
pkill -f 'nav.launch.py' 2>/dev/null || true
pkill -f lifecycle_manager 2>/dev/null || true
# bare nav2 binaries too: a setsid'd launch that gets pkilled orphans its
# children, and duplicate node names poison the whole graph
pkill -f '/opt/ros/.*/lib/nav2_' 2>/dev/null || true
pkill -f 'rc.launch.py' 2>/dev/null || true
pkill -f mode_manager 2>/dev/null || true
pkill -f rc_web 2>/dev/null || true
pkill -f rc_teleop 2>/dev/null || true
pkill -f manip_server 2>/dev/null || true
pkill -f route_demo 2>/dev/null || true
pkill -f pick_carry_demo 2>/dev/null || true
pkill -f auto_initial_pose 2>/dev/null || true
pkill -f 'robohand_gazebo' 2>/dev/null || true
pkill -f 'ros_gz' 2>/dev/null || true
pkill -f 'gz sim' 2>/dev/null || true
pkill -f 'gzserver' 2>/dev/null || true
sleep 4

cp -r /mnt/c/Users/Varsith.S/OneDrive/Desktop/opencode/robohand_ws/src/. ~/robohand_ws/src/
find ~/robohand_ws/src -name __pycache__ -type d -exec rm -rf {} + 2>/dev/null || true
# scripts must be executable for `ros2 run <pkg> <script.py>`
find ~/robohand_ws/src -name '*.py' -exec chmod +x {} +

source /opt/ros/lyrical/setup.bash
cd ~/robohand_ws
colcon build --symlink-install 2>&1 | tail -3

echo "SYNC_BUILD_DONE"
