#!/bin/bash
# Print Gazebo ground-truth pose(s):  gz_pose.sh robohand [pick_target ...]
source /opt/ros/lyrical/setup.bash
for name in "$@"; do
  echo "== $name =="
  timeout 5 gz topic -e -t /world/robohand_warehouse/dynamic_pose/info | \
    awk -v n="$name" '$0 ~ "name: \"" n "\"" {f=1; print; next} f {print; if (/w:/) exit}'
done
