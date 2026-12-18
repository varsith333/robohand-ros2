#!/bin/bash
# Restart the RC stack cleanly (kill strays, sync, relaunch, verify).
source /opt/ros/lyrical/setup.bash
source ~/robohand_ws/install/setup.bash
pkill -f 'rc.launch.py' 2>/dev/null
pkill -f mode_manager 2>/dev/null
pkill -f rc_web 2>/dev/null
pkill -f manip_server 2>/dev/null
sleep 2
bash "$(dirname "$0")/sync_only.sh" > /dev/null 2>&1
setsid nohup ros2 launch robohand_control rc.launch.py > /tmp/rcT.log 2>&1 < /dev/null &
disown
sleep 7
echo "=== rc log ==="
tail -8 /tmp/rcT.log
echo "=== port 8080 ==="
ss -tln 2>/dev/null | grep 8080 || echo NO_LISTENER
echo "=== mode ==="
timeout 6 ros2 topic echo /robot_mode --once 2>/dev/null | grep -E '^data:' | head -1
