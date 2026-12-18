#!/bin/bash
# Diagnose Nav2 bringup: which node failed and what state are they in.
source /opt/ros/lyrical/setup.bash
source ~/robohand_ws/install/setup.bash
echo "=== nav log errors ==="
grep -iE 'failed|error|abort|not active|timed? ?out' /tmp/navP.log | head -25
echo "=== node states ==="
for nd in map_server amcl controller_server planner_server behavior_server bt_navigator waypoint_follower velocity_smoother; do
  echo -n "$nd: "
  timeout 5 ros2 lifecycle get "/$nd" 2>&1 | tail -1
done
echo "=== action servers ==="
timeout 6 ros2 action list 2>/dev/null | grep -E 'navigate|follow' || echo none
