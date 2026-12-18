#!/bin/bash
# RoboHand — post-install: build workspace and verify the stack
set -e
source /opt/ros/lyrical/setup.bash

echo ">>> ROS distro:"
printenv ROS_DISTRO

echo ">>> building workspace..."
cd ~/robohand_ws
colcon build --symlink-install 2>&1 | tail -20

echo ">>> build result:"
if [ -f install/setup.bash ]; then echo "BUILD_OK"; else echo "BUILD_FAILED"; exit 1; fi

echo ">>> packages visible to ros2:"
source install/setup.bash
ros2 pkg list | grep robohand

echo ">>> key executables:"
ros2 pkg executables robohand_control

echo ">>> launch files found:"
ros2 pkg prefix robohand_gazebo >/dev/null 2>&1 && \
  ls install/robohand_gazebo/share/robohand_gazebo/launch/

echo ">>> cmd_vel type check (Nav2 side, params only — needs running nav):"
grep -rn "enable_stamped_cmd_vel" /opt/ros/lyrical/share/nav2_* 2>/dev/null | head -5 || echo "  (param not in shipped yaml — verify at runtime)"
