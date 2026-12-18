#!/bin/bash
source /opt/ros/lyrical/setup.bash
source ~/robohand_ws/install/setup.bash
echo "=== controllers (retry) ==="
for i in 1 2 3; do
  out=$(timeout 8 ros2 control list_controllers 2>&1 | grep -v 'waiting for')
  if echo "$out" | grep -q 'active'; then echo "$out"; break; fi
  sleep 2
done
echo "=== tf tree: odom -> base_footprint ==="
timeout 8 ros2 run tf2_ros tf2_echo odom base_footprint 2>&1 | head -8
echo "=== /tf publishers ==="
timeout 6 ros2 topic info /tf 2>&1 | head -4
echo "=== navP.log lifecycle errors ==="
grep -iE 'lifecycle|configure|activate|error' /tmp/navP.log | head -15
echo "=== node list ==="
timeout 8 ros2 node list 2>&1 | head -20
