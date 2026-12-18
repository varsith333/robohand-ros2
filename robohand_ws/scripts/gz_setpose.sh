#!/bin/bash
# gz_setpose.sh <entity> <x> <y> [z=0.03] [yaw=0]  — teleport a Gazebo entity.
source /opt/ros/lyrical/setup.bash
name=$1; x=$2; y=$3; z=${4:-0.03}; yaw=${5:-0}
qz=$(python3 -c "import math; print(math.sin($yaw/2))")
qw=$(python3 -c "import math; print(math.cos($yaw/2))")
timeout 8 gz service -s /world/robohand_warehouse/set_pose \
  --reqtype gz.msgs.Pose --reptype gz.msgs.Boolean --timeout 3000 \
  --req "name: \"$name\" position { x: $x y: $y z: $z } orientation { z: $qz w: $qw }"
