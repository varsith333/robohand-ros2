#!/bin/bash
# Clean bringup WITHOUT running a mission: full restart -> sim -> RC stack
# -> Nav2 -> AMCL initial pose. Leaves everything ready so you can then
# run route_demo.py (A->B) yourself in another terminal.
#
#   wsl -u varsith bash "/mnt/c/Users/Varsith.S/OneDrive/Desktop/opencode/robohand_ws/scripts/sim_ready.sh"
source /opt/ros/lyrical/setup.bash
source ~/robohand_ws/install/setup.bash
SCRIPT_DIR="$(cd "$(dirname "$0")" && pwd)"

echo "########## 1. full restart (kills stray nav/rc/sim + build) ##########"
bash "$SCRIPT_DIR/full_restart.sh"

echo "########## 2. sim ##########"
# setsid+disown: the script exits after READY, and a plain background job
# would get SIGHUP'd then — taking Gazebo down with it
setsid nohup ros2 launch robohand_gazebo sim.launch.py > /tmp/simR.log 2>&1 < /dev/null &
disown
ok=0
for i in $(seq 1 50); do
  n=$(timeout 6 ros2 control list_controllers 2>/dev/null | grep -c active)
  if [ "$n" -ge 4 ]; then ok=1; break; fi
  sleep 2
done
if [ $ok -ne 1 ]; then echo "CONTROLLERS_NOT_READY"; tail -20 /tmp/simR.log; exit 1; fi
echo "  4 controllers active"

echo "########## 3. RC stack (mode supervisor + dashboard) ##########"
setsid nohup ros2 launch robohand_control rc.launch.py > /tmp/rcR.log 2>&1 < /dev/null &
disown
sleep 5
mode=$(timeout 6 ros2 topic echo /robot_mode --once 2>/dev/null | grep -E '^data:' | head -1)
if [ -n "$mode" ]; then echo "  $mode (dashboard: http://localhost:8080)"; else echo "  MODE_MANAGER_NOT_ANSWERING"; fi

echo "########## 4. Nav2 (race-safe bringup) ##########"
nav_ok=0
for attempt in 1 2 3; do
  echo "  attempt $attempt"
  pkill -f nav.launch.py 2>/dev/null
  sleep 3
  setsid nohup ros2 launch robohand_navigation nav.launch.py \
    map:=/home/varsith/robohand_ws/maps/route_ab.yaml > /tmp/navR.log 2>&1 < /dev/null &
  disown
  sleep 30
  all_ok=1
  for nd in map_server amcl controller_server planner_server behavior_server bt_navigator waypoint_follower velocity_smoother; do
    st=$(timeout 6 ros2 lifecycle get "/$nd" 2>&1 | tail -1)
    case "$st" in *active*) ;; *) all_ok=0; echo "    $nd: $st" ;; esac
  done
  if [ $all_ok -eq 1 ]; then
    sleep 6
    st=$(timeout 6 ros2 lifecycle get /bt_navigator 2>&1 | tail -1)
    case "$st" in *active*) nav_ok=1; break ;; *) echo "    bt_navigator late-fail: $st" ;; esac
  fi
done
if [ $nav_ok -ne 1 ]; then echo "NAV_NOT_ACTIVE"; tail -25 /tmp/navR.log; exit 1; fi
echo "  all 8 active (stable)"

echo "########## 5. AMCL initial pose from ground truth ##########"
sleep 6
timeout 8 gz topic -e -t /world/robohand_warehouse/dynamic_pose/info 2>/dev/null | \
  awk '/name: "robohand"/ {f=1}
       f && /position/ {p=1; next}
       f && /orientation/ {p=2; next}
       p==1 && /x:/ {gx=$2}
       p==1 && /y:/ {gy=$2}
       p==1 && /z:/ {p=0}
       p==2 && /z:/ {qz=$2}
       p==2 && /w:/ {qw=$2; printf "%s %s %s %s\n", gx, gy, qz, qw; exit}' > /tmp/gtposeR.txt
echo "  GT: $(cat /tmp/gtposeR.txt)"
python3 - << 'EOF'
import math, time, rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.duration import Duration
from geometry_msgs.msg import PoseWithCovarianceStamped
gx, gy, qz, qw = [float(v) for v in open('/tmp/gtposeR.txt').read().split()]
rclpy.init()
n = Node('initpose_ready',
         parameter_overrides=[Parameter('use_sim_time',
                                        Parameter.Type.BOOL, True)])
box = {}
n.create_subscription(PoseWithCovarianceStamped, '/amcl_pose',
                      lambda m: box.__setitem__('m', m), 1)
end = time.time() + 8
while 'm' not in box and time.time() < end:
    rclpy.spin_once(n, timeout_sec=0.2)
ok = False
if 'm' in box:
    p = box['m'].pose.pose.position
    d = math.hypot(p.x - gx, p.y - gy)
    ok = d < 0.30
    print(f'  amcl ({p.x:.3f}, {p.y:.3f}) vs GT ({gx:.3f}, {gy:.3f}) err {d:.3f} m')
else:
    print('  no /amcl_pose yet')
print(f'  auto-init {"OK" if ok else "MISSING/WRONG -> publishing manually"}')
if not ok:
    pub = n.create_publisher(PoseWithCovarianceStamped, '/initialpose', 1)
    time.sleep(1.0)
    msg = PoseWithCovarianceStamped()
    msg.header.frame_id = 'map'
    msg.header.stamp = (n.get_clock().now() - Duration(seconds=0.3)).to_msg()
    msg.pose.pose.position.x = gx; msg.pose.pose.position.y = gy
    msg.pose.pose.orientation.z = qz; msg.pose.pose.orientation.w = qw
    msg.pose.covariance[0] = 0.25; msg.pose.covariance[7] = 0.25
    msg.pose.covariance[35] = 0.07
    for _ in range(3):
        pub.publish(msg); rclpy.spin_once(n, timeout_sec=0.3)
    print('  initial pose published')
n.destroy_node(); rclpy.shutdown()
EOF

echo "########## READY ##########"
echo "Run the A->B mission from PowerShell:"
echo '  wsl -u varsith bash -c "source /opt/ros/lyrical/setup.bash; source ~/robohand_ws/install/setup.bash; ros2 run robohand_control route_demo.py 3.0 -2.0 --ros-args -p use_sim_time:=true"'
