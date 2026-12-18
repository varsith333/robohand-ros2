#!/bin/bash
# Fast smoke test of the manipulation stack (2-3 min):
#   T1  ground-truth bridge delivers robohand + pick_target poses
#   T2  arm FollowJointTrajectory works and HOLDS against gravity
#   T3  gripper ParallelGripperCommand works (open + close, no box)
#   T4  gz set_pose service moves the roadblock (for the dynamic test)
source /opt/ros/lyrical/setup.bash
source ~/robohand_ws/install/setup.bash
SCRIPT_DIR="$(cd "$(dirname "$0")" && pwd)"

echo "########## restart + build ##########"
bash "$SCRIPT_DIR/full_restart.sh"

echo "########## launch sim ##########"
ros2 launch robohand_gazebo sim.launch.py > /tmp/simS.log 2>&1 &
ok=0
for i in $(seq 1 50); do
  n=$(timeout 6 ros2 control list_controllers 2>/dev/null | grep -c active)
  if [ "$n" -ge 4 ]; then ok=1; break; fi
  sleep 2
done
if [ $ok -ne 1 ]; then echo "CONTROLLERS_NOT_READY"; tail -20 /tmp/simS.log; exit 1; fi
echo "  4 controllers active"

echo "########## T1: ground-truth bridge ##########"
timeout 8 ros2 topic echo /world/robohand_warehouse/dynamic_pose/info --once 2>/dev/null | \
  grep -E 'child_frame_id' | head -8
n=$(timeout 8 ros2 topic echo /world/robohand_warehouse/dynamic_pose/info --once 2>/dev/null | grep -c child_frame_id)
if [ "$n" -gt 0 ]; then echo "  T1 BRIDGE_OK ($n entities)"; else echo "  T1 BRIDGE_FAIL"; fi
echo -n "  entities from gz directly: "
timeout 6 gz topic -e -t /world/robohand_warehouse/dynamic_pose/info 2>/dev/null | \
  grep 'name:' | tr '\n' ' '; echo

echo "########## T2: arm goal + hold against gravity ##########"
timeout 30 ros2 run robohand_control arm_client.py 0.0 1.0 0.5 2>&1 | tail -3
sleep 1
echo -n "  joint_states right after goal: "
timeout 6 ros2 topic echo /joint_states --once 2>/dev/null | \
  python3 -c "import sys,yaml; d=yaml.safe_load(sys.stdin.read()); print(dict(zip(d['name'], [round(v,3) for v in d['position']])))" 2>/dev/null || echo "(parse failed)"
sleep 5
echo -n "  joint_states 5 s later (sag = PID problem): "
timeout 6 ros2 topic echo /joint_states --once 2>/dev/null | \
  python3 -c "import sys,yaml; d=yaml.safe_load(sys.stdin.read()); print(dict(zip(d['name'], [round(v,3) for v in d['position']])))" 2>/dev/null || echo "(parse failed)"
timeout 30 ros2 run robohand_control arm_client.py 0.0 0.0 0.0 2>&1 | tail -2

echo "########## T3: gripper open + close ##########"
timeout 25 ros2 run robohand_control gripper_client.py --position 0.115 2>&1 | tail -3
timeout 25 ros2 run robohand_control gripper_client.py --position 0.03 2>&1 | tail -3
timeout 25 ros2 run robohand_control gripper_client.py --position 0.115 2>&1 | tail -2

echo "########## T4: gz set_pose service (roadblock) ##########"
timeout 8 gz service -l 2>/dev/null | grep robohand_warehouse > /tmp/gz_services.txt
echo "  services: $(tr '\n' ' ' < /tmp/gz_services.txt)"
res=$(timeout 8 gz service -s /world/robohand_warehouse/set_pose \
  --reqtype gz.msgs.Pose --reptype gz.msgs.Boolean --timeout 3000 \
  --req 'name: "roadblock" position { x: 1.2 y: -0.6 z: 0.5 } orientation { z: 0 w: 1 }' 2>&1 | tail -1)
echo "  set_pose -> $res"
echo -n "  roadblock in dynamic_pose now: "
timeout 6 gz topic -e -t /world/robohand_warehouse/dynamic_pose/info 2>/dev/null | \
  awk '/name: "roadblock"/ {f=1} f && /position/ {p=1} p && /x:/ {x=$2} p && /y:/ {y=$2} p && /z:/ {printf "(%s, %s)\n", x, y; exit}'
# put it back
timeout 8 gz service -s /world/robohand_warehouse/set_pose \
  --reqtype gz.msgs.Pose --reptype gz.msgs.Boolean --timeout 3000 \
  --req 'name: "roadblock" position { x: 0.9 y: -0.6 z: 0.5 } orientation { z: 0 w: 1 }' > /dev/null 2>&1
echo "SMOKE_DONE"
