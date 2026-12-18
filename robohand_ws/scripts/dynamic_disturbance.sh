#!/bin/bash
# Dynamic-disturbance test: drive A->B while the roadblock is SLID onto the
# path mid-run. The original roadblock is baked into the static map at
# (0.9,-0.6); the new spot (2.4,-1.6) is NOT in the map, so only the live
# obstacle layer can see it — Nav2 must re-plan on the fly and still reach B.
#
#   wsl -u varsith bash "/mnt/c/Users/Varsith.S/OneDrive/Desktop/opencode/robohand_ws/scripts/dynamic_disturbance.sh"
source /opt/ros/lyrical/setup.bash
source ~/robohand_ws/install/setup.bash
SCRIPT_DIR="$(cd "$(dirname "$0")" && pwd)"

echo "########## 1. full restart ##########"
bash "$SCRIPT_DIR/full_restart.sh"

echo "########## 2. launch sim ##########"
# setsid+disown: keep Gazebo alive after this script exits
setsid nohup ros2 launch robohand_gazebo sim.launch.py > /tmp/simD.log 2>&1 < /dev/null &
disown
ok=0
for i in $(seq 1 50); do
  n=$(timeout 6 ros2 control list_controllers 2>/dev/null | grep -c active)
  if [ "$n" -ge 4 ]; then ok=1; break; fi
  sleep 2
done
if [ $ok -ne 1 ]; then echo "CONTROLLERS_NOT_READY"; tail -20 /tmp/simD.log; exit 1; fi
echo "  4 controllers active"

echo "########## 2b. RC stack (mode supervisor + web dashboard) ##########"
setsid nohup ros2 launch robohand_control rc.launch.py > /tmp/rcD.log 2>&1 < /dev/null &
disown
sleep 5
mode=$(timeout 6 ros2 topic echo /robot_mode --once 2>/dev/null | grep -E '^data:' | head -1)
if [ -n "$mode" ]; then echo "  $mode (web dashboard: http://localhost:8080)"; else echo "  MODE_MANAGER_NOT_ANSWERING"; fi

echo "########## 3. launch Nav2 on saved clean map ##########"
# up to 3 attempts: bt_navigator's activation can race planner_server's
# action server on a cold start and the lifecycle manager aborts bringup
nav_ok=0
for attempt in 1 2 3; do
  echo "  attempt $attempt"
  pkill -f nav.launch.py 2>/dev/null
  sleep 3
  ros2 launch robohand_navigation nav.launch.py map:=/home/varsith/robohand_ws/maps/route_ab.yaml > /tmp/navD.log 2>&1 &
  sleep 30
  all_ok=1
  for nd in map_server amcl controller_server planner_server behavior_server bt_navigator waypoint_follower velocity_smoother; do
    st=$(timeout 6 ros2 lifecycle get /$nd 2>&1 | tail -1)
    case "$st" in *active*) ;; *) all_ok=0; echo "  $nd: $st" ;; esac
  done
  if [ $all_ok -eq 1 ]; then
    sleep 6
    st=$(timeout 6 ros2 lifecycle get /bt_navigator 2>&1 | tail -1)
    case "$st" in *active*) nav_ok=1; break ;; *) echo "  bt_navigator late-fail: $st" ;; esac
  fi
done
if [ $nav_ok -ne 1 ]; then echo "NAV_NOT_ACTIVE"; tail -25 /tmp/navD.log; exit 1; fi
echo "  all 8 active (stable)"

echo "########## 4. initial pose (auto, with manual fallback) ##########"
sleep 8
timeout 8 gz topic -e -t /world/robohand_warehouse/dynamic_pose/info 2>/dev/null | \
  awk '/name: "robohand"/ {f=1}
       f && /position/ {p=1; next}
       f && /orientation/ {p=2; next}
       p==1 && /x:/ {gx=$2}
       p==1 && /y:/ {gy=$2}
       p==1 && /z:/ {p=0}
       p==2 && /z:/ {qz=$2}
       p==2 && /w:/ {qw=$2; printf "%s %s %s %s\n", gx, gy, qz, qw; exit}' > /tmp/gtposeD.txt
echo "  GT: $(cat /tmp/gtposeD.txt)"
python3 - << 'EOF'
import os, math, time, rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.duration import Duration
from geometry_msgs.msg import PoseWithCovarianceStamped
gx, gy, qz, qw = [float(v) for v in open('/tmp/gtposeD.txt').read().split()]
rclpy.init()
n = Node('initpose_dyn',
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
    # 0.3 s in the past: AMCL's odom->base TF lags "now" by 10-20 ms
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

echo "########## 5. A->B mission + mid-route disturbance ##########"
timeout 400 ros2 run robohand_control route_demo.py 3.0 -2.0 --ros-args -p use_sim_time:=true > /tmp/dyn_mission.log 2>&1 &
MISSION=$!

# wait until the robot is past x=1.0 (it has cleared the mapped roadblock)
placed=0
for i in $(seq 1 45); do
  if ! kill -0 $MISSION 2>/dev/null; then break; fi
  rx=$(timeout 6 gz topic -e -t /world/robohand_warehouse/dynamic_pose/info 2>/dev/null | \
    awk '/name: "robohand"/ {f=1} f && /position/ {p=1} p && /x:/ {print $2; exit}')
  echo "  robot x = ${rx:-?}"
  ok=$(python3 -c "print(1 if (${rx:-0} > 1.0) else 0)" 2>/dev/null || echo 0)
  if [ "$ok" = "1" ]; then placed=1; break; fi
  sleep 3
done

if [ $placed = 1 ]; then
  echo "  >>> sliding roadblock (0.9,-0.6) -> (2.4,-1.6), directly on the path <<<<"
  for step in 1 2 3 4 5 6; do
    px=$(python3 -c "print(round(0.9 + (2.4-0.9)*$step/6, 3))")
    py=$(python3 -c "print(round(-0.6 + (-1.6+0.6)*$step/6, 3))")
    res=$(timeout 8 gz service -s /world/robohand_warehouse/set_pose \
      --reqtype gz.msgs.Pose --reptype gz.msgs.Boolean --timeout 3000 \
      --req "name: \"roadblock\" position { x: $px y: $py z: 0.5 } orientation { z: 0 w: 1 }" 2>&1 | tail -1)
    echo "    step $step -> ($px, $py) : $res"
    sleep 0.5
  done
else
  echo "  robot never passed x=1.0 - disturbance NOT placed (mission may have ended)"
fi

wait $MISSION
echo "########## 6. mission log ##########"
grep -E 'DISTURBANCE|ARRIVED|Mission|failed' /tmp/dyn_mission.log | tail -8

echo "########## 7. verification ##########"
echo -n "  robot GT: "
timeout 8 gz topic -e -t /world/robohand_warehouse/dynamic_pose/info 2>/dev/null | \
  awk '/name: "robohand"/ {f=1} f && /position/ {p=1} p && /x:/ {x=$2} p && /y:/ {y=$2} p && /z:/ {printf "(%s, %s)\n", x, y; exit}'
echo -n "  roadblock GT: "
timeout 8 gz topic -e -t /world/robohand_warehouse/dynamic_pose/info 2>/dev/null | \
  awk '/name: "roadblock"/ {f=1} f && /position/ {p=1} p && /x:/ {x=$2} p && /y:/ {y=$2} p && /z:/ {printf "(%s, %s)\n", x, y; exit}'
grep -iE 'abort|failed to plan|error_code:2' /tmp/navD.log | tail -3
echo "DYNAMIC_DONE"
