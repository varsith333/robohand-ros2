#!/bin/bash
# Open the LiDAR / costmap view (RViz2) alongside Gazebo for demos.
# Uses WSLg: the window appears on the Windows desktop automatically.
export DISPLAY=${DISPLAY:-:0}
export XDG_RUNTIME_DIR=${XDG_RUNTIME_DIR:-/mnt/wslg/runtime-dir}
# WSLg offers both Wayland and X11: Ogre embeds via GLX, so Qt must also
# be on X11 — otherwise the parent window handle is a Wayland surface and
# Ogre fails with "Invalid parentWindowHandle (wrong server or screen)".
export QT_QPA_PLATFORM=xcb
source /opt/ros/lyrical/setup.bash
source ~/robohand_ws/install/setup.bash

CFG=~/robohand_ws/src/robohand_description/rviz/lidar_demo.rviz
if [ ! -f "$CFG" ]; then
  CFG="/mnt/c/Users/Varsith.S/OneDrive/Desktop/opencode/robohand_ws/src/robohand_description/rviz/lidar_demo.rviz"
fi

pkill -x rviz2 2>/dev/null
sleep 1
setsid nohup rviz2 -d "$CFG" > /tmp/rviz.log 2>&1 < /dev/null &
disown
sleep 7

if pgrep -x rviz2 > /dev/null; then
  echo "RVIZ_UP - the LiDAR window should be on your desktop"
else
  echo "RVIZ_FAILED - log tail:"
  tail -25 /tmp/rviz.log
  exit 1
fi
grep -iE 'error|warn' /tmp/rviz.log | head -5
