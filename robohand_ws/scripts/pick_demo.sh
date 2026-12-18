#!/bin/bash
# One-shot: restart -> sim -> Nav2 -> AMCL auto-init -> PICK the red box,
# CARRY it on the cargo deck to B (roadblock detour), UNLOAD at B.
#
#   wsl -u varsith bash "/mnt/c/Users/Varsith.S/OneDrive/Desktop/opencode/robohand_ws/scripts/pick_demo.sh"
source /opt/ros/lyrical/setup.bash
source ~/robohand_ws/install/setup.bash
SCRIPT_DIR="$(cd "$(dirname "$0")" && pwd)"

echo "########## 1. full restart ##########"
bash "$SCRIPT_DIR/full_restart.sh"

echo "########## 2. launch sim ##########"
# setsid+disown: keep Gazebo alive after this script exits
setsid nohup ros2 launch robohand_gazebo sim.launch.py > /tmp/simP.log 2>&1 < /dev/null &
disown
ok=0
for i in $(seq 1 50); do
  n=$(timeout 6 ros2 control list_controllers 2>/dev/null | grep -c active)
  if [ "$n" -ge 4 ]; then ok=1; break; fi
  sleep 2
done
if [ $ok -ne 1 ]; then echo "CONTROLLERS_NOT_READY"; tail -20 /tmp/simP.log; exit 1; fi
echo "  4 controllers active"

# remember what gz services exist (used by the dynamic-disturbance test)
timeout 6 gz service -l 2>/dev/null | grep robohand_warehouse > /tmp/gz_services.txt
echo "  gz services: $(wc -l < /tmp/gz_services.txt) (saved /tmp/gz_services.txt)"

echo "########## 2b. RC stack (mode supervisor + web dashboard) ##########"
setsid nohup ros2 launch robohand_control rc.launch.py > /tmp/rcP.log 2>&1 < /dev/null &
disown
sleep 5
mode=$(timeout 6 ros2 topic echo /robot_mode --once 2>/dev/null | grep -E '^data:' | head -1)
if [ -n "$mode" ]; then echo "  $mode (web dashboard: http://localhost:8080)"; else echo "  MODE_MANAGER_NOT_ANSWERING"; tail -10 /tmp/rcP.log; fi

echo "########## 3. launch Nav2 on saved clean map ##########"
# Up to 3 attempts: on a cold start bt_navigator's activation can race
# planner_server's action server (1 s wait) and the lifecycle manager
# aborts the whole bringup — a retry clears it.
nav_ok=0
for attempt in 1 2 3; do
  echo "  attempt $attempt"
  pkill -f nav.launch.py 2>/dev/null
  sleep 3
  ros2 launch robohand_navigation nav.launch.py map:=/home/varsith/robohand_ws/maps/route_ab.yaml > /tmp/navP.log 2>&1 &
  sleep 30
  all_ok=1
  for nd in map_server amcl controller_server planner_server behavior_server bt_navigator waypoint_follower velocity_smoother; do
    st=$(timeout 6 ros2 lifecycle get /$nd 2>&1 | tail -1)
    case "$st" in *active*) ;; *) all_ok=0; echo "  $nd: $st" ;; esac
  done
  if [ $all_ok -eq 1 ]; then
    sleep 6   # catch a late lifecycle abort (the race above lands ~28 s)
    st=$(timeout 6 ros2 lifecycle get /bt_navigator 2>&1 | tail -1)
    case "$st" in *active*) nav_ok=1; break ;; *) echo "  bt_navigator late-fail: $st" ;; esac
  fi
done
if [ $nav_ok -ne 1 ]; then echo "NAV_NOT_ACTIVE"; tail -25 /tmp/navP.log; exit 1; fi
echo "  all 8 active (stable)"

echo "########## 4. AMCL initial pose (auto from nav.launch.py) ##########"
sleep 8
amcl=$(timeout 8 ros2 topic echo /amcl_pose --once 2>/dev/null | grep -E '^ *x:|^ *y:' | head -2 | tr -d ' x:' | tr '\n' ' ')
echo "  amcl: $amcl"
# fallback: if auto-init did not land AMCL near the ground truth, do it manually
timeout 8 gz topic -e -t /world/robohand_warehouse/dynamic_pose/info 2>/dev/null | \
  awk '/name: "robohand"/ {f=1}
       f && /position/ {p=1; next}
       f && /orientation/ {p=2; next}
       p==1 && /x:/ {gx=$2}
       p==1 && /y:/ {gy=$2}
       p==1 && /z:/ {p=0}
       p==2 && /z:/ {qz=$2}
       p==2 && /w:/ {qw=$2; printf "%s %s %s %s\n", gx, gy, qz, qw; exit}' > /tmp/gtpose.txt
echo "  GT  : $(cat /tmp/gtpose.txt)"
python3 - << 'EOF'
import os, math, time, rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.duration import Duration
from geometry_msgs.msg import PoseWithCovarianceStamped
gx, gy, qz, qw = [float(v) for v in open('/tmp/gtpose.txt').read().split()]
rclpy.init()
n = Node('initpose_fallback',
         parameter_overrides=[Parameter('use_sim_time',
                                        Parameter.Type.BOOL, True)])
box = {}
n.create_subscription(PoseWithCovarianceStamped, '/amcl_pose', lambda m: box.__setitem__('m', m), 1)
end = time.time() + 5
while 'm' not in box and time.time() < end:
    rclpy.spin_once(n, timeout_sec=0.2)
ok = False
if 'm' in box:
    p = box['m'].pose.pose.position
    ok = math.hypot(p.x - gx, p.y - gy) < 0.30
print(f'  auto-init {"OK" if ok else "MISSING/WRONG -> publishing manually"}')
if not ok:
    pub = n.create_publisher(PoseWithCovarianceStamped, '/initialpose', 1)
    time.sleep(1.0)
    msg = PoseWithCovarianceStamped()
    msg.header.frame_id = 'map'
    # 0.3 s in the past: AMCL's odom->base TF lags "now" by 10-20 ms and
    # rejects future-stamped initial poses.
    msg.header.stamp = (n.get_clock().now() - Duration(seconds=0.3)).to_msg()
    msg.pose.pose.position.x = gx; msg.pose.pose.position.y = gy
    msg.pose.pose.orientation.z = qz; msg.pose.pose.orientation.w = qw
    msg.pose.covariance[0] = 0.25; msg.pose.covariance[7] = 0.25; msg.pose.covariance[35] = 0.07
    for _ in range(3):
        pub.publish(msg); rclpy.spin_once(n, timeout_sec=0.3)
    print('  manual initial pose published')
n.destroy_node(); rclpy.shutdown()
EOF
sleep 4

echo "########## 5. PICK -> CARRY -> DELIVER ##########"
timeout 700 ros2 run robohand_control pick_carry_demo.py 3.0 -2.0 --ros-args -p use_sim_time:=true 2>&1 | tee /tmp/pickP.log | tail -90

echo "########## 6. final verification (ground truth) ##########"
echo -n "  robot: "
timeout 8 gz topic -e -t /world/robohand_warehouse/dynamic_pose/info 2>/dev/null | \
  awk '/name: "robohand"/ {f=1} f && /position/ {p=1} p && /x:/ {x=$2} p && /y:/ {y=$2} p && /z:/ {printf "(%s, %s)\n", x, y; exit}'
echo -n "  box  : "
timeout 8 gz topic -e -t /world/robohand_warehouse/dynamic_pose/info 2>/dev/null | \
  awk '/name: "pick_target"/ {f=1} f && /position/ {p=1} p && /x:/ {x=$2} p && /y:/ {y=$2} p && /z:/ {printf "(%s, %s) z=%s\n", x, y, $2; exit}'
echo "  nav errors:"
grep -iE 'abort|failed to plan|error_code:2' /tmp/navP.log | tail -3
grep -E 'MISSION' /tmp/pickP.log | tail -2
echo "PICK_DEMO_DONE"
