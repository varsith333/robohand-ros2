#!/bin/bash
# Bring Nav2 up on the saved map (3-attempt race-safe bringup) and
# verify AMCL gets the ground-truth initial pose. Safe to re-run.
source /opt/ros/lyrical/setup.bash
source ~/robohand_ws/install/setup.bash

nav_ok=0
for attempt in 1 2 3; do
  echo "attempt $attempt"
  pkill -f nav.launch.py 2>/dev/null
  sleep 3
  setsid nohup ros2 launch robohand_navigation nav.launch.py \
    map:=/home/varsith/robohand_ws/maps/route_ab.yaml > /tmp/navP.log 2>&1 < /dev/null &
  disown
  sleep 30
  all_ok=1
  for nd in map_server amcl controller_server planner_server behavior_server bt_navigator waypoint_follower velocity_smoother; do
    st=$(timeout 6 ros2 lifecycle get "/$nd" 2>&1 | tail -1)
    case "$st" in *active*) ;; *) all_ok=0; echo "  $nd: $st" ;; esac
  done
  if [ $all_ok -eq 1 ]; then
    sleep 6
    st=$(timeout 6 ros2 lifecycle get /bt_navigator 2>&1 | tail -1)
    case "$st" in *active*) nav_ok=1; break ;; *) echo "  bt_navigator late-fail: $st" ;; esac
  fi
done
if [ $nav_ok -ne 1 ]; then echo "NAV_NOT_ACTIVE"; tail -25 /tmp/navP.log; exit 1; fi
echo "all 8 lifecycle nodes active"

# ground-truth initial pose for AMCL (auto_initial_pose node in nav.launch
# does this too; this is a belt-and-braces check)
timeout 8 gz topic -e -t /world/robohand_warehouse/dynamic_pose/info 2>/dev/null | \
  awk '/name: "robohand"/ {f=1}
       f && /position/ {p=1; next}
       f && /orientation/ {p=2; next}
       p==1 && /x:/ {gx=$2}
       p==1 && /y:/ {gy=$2}
       p==1 && /z:/ {p=0}
       p==2 && /z:/ {qz=$2}
       p==2 && /w:/ {qw=$2; printf "%s %s %s %s\n", gx, gy, qz, qw; exit}' > /tmp/gtpose.txt
echo "GT: $(cat /tmp/gtpose.txt)"
sleep 4
python3 - << 'EOF'
import math, time, rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.duration import Duration
from geometry_msgs.msg import PoseWithCovarianceStamped
gx, gy, qz, qw = [float(v) for v in open('/tmp/gtpose.txt').read().split()]
rclpy.init()
n = Node('initpose_check',
         parameter_overrides=[Parameter('use_sim_time',
                                        Parameter.Type.BOOL, True)])
box = {}
n.create_subscription(PoseWithCovarianceStamped, '/amcl_pose',
                      lambda m: box.__setitem__('m', m), 1)
end = time.time() + 6
while 'm' not in box and time.time() < end:
    rclpy.spin_once(n, timeout_sec=0.2)
ok = False
if 'm' in box:
    p = box['m'].pose.pose.position
    ok = math.hypot(p.x - gx, p.y - gy) < 0.30
print(f'AMCL pose: {"OK" if ok else "WRONG/MISSING -> publishing manually"}')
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
    print('initial pose published')
n.destroy_node(); rclpy.shutdown()
EOF
echo NAV_READY
