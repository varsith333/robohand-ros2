#!/bin/bash
# Restart sim + nav on the already-saved clean map, instrument, then A->B mission.
source /opt/ros/lyrical/setup.bash
source ~/robohand_ws/install/setup.bash

echo "########## 1. full restart ##########"
SCRIPT_DIR="$(cd "$(dirname "$0")" && pwd)"
bash "$SCRIPT_DIR/full_restart.sh"

echo "########## 2. launch sim ##########"
ros2 launch robohand_gazebo sim.launch.py > /tmp/simA.log 2>&1 &
ok=0
for i in $(seq 1 50); do
  n=$(timeout 6 ros2 control list_controllers 2>/dev/null | grep -c active)
  if [ "$n" -ge 4 ]; then ok=1; break; fi
  sleep 2
done
if [ $ok -ne 1 ]; then echo "CONTROLLERS_NOT_READY"; tail -20 /tmp/simA.log; exit 1; fi
echo "  4 controllers active"

echo "########## 3. launch Nav2 on saved clean map ##########"
ros2 launch robohand_navigation nav.launch.py map:=/home/varsith/robohand_ws/maps/route_ab.yaml > /tmp/navA.log 2>&1 &
sleep 28
all_ok=1
for nd in map_server amcl controller_server planner_server behavior_server bt_navigator waypoint_follower velocity_smoother; do
  st=$(timeout 6 ros2 lifecycle get /$nd 2>&1 | tail -1)
  case "$st" in *active*) ;; *) all_ok=0; echo "  $nd: $st" ;; esac
done
if [ $all_ok -ne 1 ]; then echo "NAV_NOT_ACTIVE"; tail -25 /tmp/navA.log; exit 1; fi
echo "  all 8 active"

echo "########## 4. init pose from GT ##########"
timeout 8 gz topic -e -t /world/robohand_warehouse/dynamic_pose/info 2>/dev/null | \
  awk '/name: "robohand"/ {f=1}
       f && /position/ {p=1; next}
       f && /orientation/ {p=2; next}
       p==1 && /x:/ {gx=$2}
       p==1 && /y:/ {gy=$2}
       p==1 && /z:/ {p=0}
       p==2 && /z:/ {qz=$2}
       p==2 && /w:/ {qw=$2; printf "%s %s %s %s\n", gx, gy, qz, qw; exit}' > /tmp/gtpose.txt
echo "  GT: $(cat /tmp/gtpose.txt)"
export GTP="$(cat /tmp/gtpose.txt)"
python3 - << 'EOF'
import os, time, math, rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseWithCovarianceStamped
gx, gy, qz, qw = [float(v) for v in os.environ['GTP'].split()]
print(f'  init -> ({gx:.3f}, {gy:.3f}, yaw={math.degrees(2*math.atan2(qz,qw)):.1f})')
rclpy.init(); n = Node('initposeA')
pub = n.create_publisher(PoseWithCovarianceStamped, '/initialpose', 1)
time.sleep(1.0)
msg = PoseWithCovarianceStamped()
msg.header.frame_id = 'map'; msg.header.stamp = n.get_clock().now().to_msg()
msg.pose.pose.position.x = gx; msg.pose.pose.position.y = gy
msg.pose.pose.orientation.z = qz; msg.pose.pose.orientation.w = qw
msg.pose.covariance[0] = 0.25; msg.pose.covariance[7] = 0.25; msg.pose.covariance[35] = 0.07
for _ in range(3):
    pub.publish(msg); rclpy.spin_once(n, timeout_sec=0.3)
n.destroy_node(); rclpy.shutdown()
print('  published')
EOF
sleep 4
echo -n "  AMCL: "
timeout 8 ros2 topic echo /amcl_pose --once 2>/dev/null | grep -E '^ *x:|^ *y:' | head -2 | tr '\n' ' '; echo

echo "########## 5. PRE-MISSION DIAGNOSTICS ##########"
python3 - << 'EOF'
import time, math, os, collections, rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from nav_msgs.msg import OccupancyGrid

gx, gy, gqz, gqw = [float(v) for v in os.environ['GTP'].split()]
gyaw = 2*math.atan2(gqz, gqw)

rclpy.init(); n = Node('premed')
scans, costs = {}, {}
n.create_subscription(LaserScan, '/scan', lambda m: scans.__setitem__('m', m), 1)
n.create_subscription(OccupancyGrid, '/global_costmap/costmap', lambda m: costs.__setitem__('m', m), 1)
end = time.time()+10
while (not scans or not costs) and time.time()<end:
    rclpy.spin_once(n, timeout_sec=0.2)

scan = scans.get('m')
print('--- D1: raw scan ---')
if scan:
    bins = collections.Counter()
    for r in scan.ranges:
        if scan.range_min < r < scan.range_max:
            bins[int(r*2)/2] += 1
    print('  hist(<3m):', {f'{b:.1f}': c for b, c in sorted(bins.items()) if b < 3.0})
    out = []
    for i, r in enumerate(scan.ranges):
        if 0.35 < r < 1.2:
            a = math.degrees(scan.angle_min + i*scan.angle_increment)
            out.append(f'{a:.0f}:{r:.2f}')
    print(f'  returns 0.35-1.2m ({len(out)}):', ' '.join(out[:70]))
else:
    print('  NO SCAN')

m = costs.get('m')
print('--- D2/D3: live global costmap ---')
if m:
    w, h, r = m.info.width, m.info.height, m.info.resolution
    ox, oy = m.info.origin.position.x, m.info.origin.position.y
    def v(wx, wy):
        mx, my = int((wx-ox)/r), int((wy-oy)/r)
        return m.data[my*w+mx] if 0 <= mx < w and 0 <= my < h else -999
    vr, v0, vg = v(gx, gy), v(0,0), v(3,-2)
    print(f'  robot({gx:.2f},{gy:.2f})={vr}  spawn(0,0)={v0}  goal(3,-2)={vg}')
    if vr >= 95: print('  *** START_BLOCKED ***')
    if vg >= 95: print('  *** GOAL_BLOCKED ***')

    # window around robot +-1.6 m, 1 char = 0.1 m
    print(f'  window robot +/-1.6m (#=100 I=99 7-9=70-99 +=30-69 -=1-29 .=0 ?=-1):')
    x0 = int((gx-1.6-ox)/r); x1 = int((gx+1.6-ox)/r)
    for myy in range(int((gy+1.6-oy)/r), int((gy-1.6-oy)/r)-1, -2):
        row = ''
        for mxx in range(x0, x1+1, 2):
            vs = []
            for dy in (0,1):
                for dx in (0,1):
                    a, b = mxx+dx, myy+dy
                    if 0 <= a < w and 0 <= b < h: vs.append(m.data[b*w+a])
            if not vs: row += ' '; continue
            q = max(vs)
            row += '?' if q < 0 else ('#' if q >= 100 else ('I' if q >= 95 else
                   (str(q//10) if q >= 30 else ('+' if q > 0 else '.'))))
        print(f'   {myy*r+oy:6.2f} ' + row)

    # corridor band: worst value within +-0.5 m of the S->G line, every 0.1 m
    print('  corridor band worst-of +-0.5m along robot->goal (.=free +=<95 #=>=95 ?=unknown):')
    band = ''
    for k in range(31):
        t = k/30
        lx, ly = gx + (3.0-gx)*t, gy + (-2.0-gy)*t
        worst = 0
        for s in [i/10 for i in range(-5, 6)]:
            # perpendicular offset
            dx, dy = 3.0-gx, -2.0-gy
            L = math.hypot(dx, dy)
            px, py = lx - s*dy/L, ly + s*dx/L
            q = v(px, py)
            if q == -999: worst = max(worst, 200)
            elif q < 0: worst = max(worst, 150)
            else: worst = max(worst, q)
        band += ('?' if worst == 150 else ('X' if worst == 200 else
                 ('#' if worst >= 95 else ('+' if worst >= 30 else '.'))))
    print('   ' + band)
else:
    print('  NO COSTMAP')

# D4: direct planner probe
print('--- D4: planner probe compute_path_to_pose robot->(3,-2) ---')
from rclpy.action import ActionClient
from nav2_msgs.action import ComputePathToPose
from geometry_msgs.msg import PoseStamped
ac = ActionClient(n, ComputePathToPose, 'compute_path_to_pose')
if ac.wait_for_server(timeout_sec=8):
    goal = ComputePathToPose.Goal()
    goal.start = PoseStamped(); goal.start.header.frame_id = 'map'
    goal.start.pose.position.x = gx; goal.start.pose.position.y = gy
    goal.start.pose.orientation.z = gqz; goal.start.pose.orientation.w = gqw
    goal.goal = PoseStamped(); goal.goal.header.frame_id = 'map'
    goal.goal.pose.position.x = 3.0; goal.goal.pose.position.y = -2.0
    goal.goal.pose.orientation.w = 1.0
    goal.use_start = True
    fut = ac.send_goal_async(goal)
    rclpy.spin_until_future_complete(n, fut, timeout_sec=10)
    g = fut.result()
    if g and g.accepted:
        rf = g.get_result_async()
        rclpy.spin_until_future_complete(n, rf, timeout_sec=10)
        res = rf.result()
        if res:
            rr = res.result
            print(f'  {"OK" if rr.poses else "FAIL"} pts={len(rr.poses)} code={rr.error_code} msg={rr.error_msg[:90]!r}')
        else:
            print('  TIMEOUT')
    else:
        print('  REJECTED')
else:
    print('  no server')
n.destroy_node(); rclpy.shutdown()
EOF

echo "########## 6. A -> B MISSION ##########"
timeout 400 ros2 run robohand_control route_demo.py 3.0 -2.0 2>&1 | tail -55

echo "########## 7. final verification ##########"
echo -n "  GT  : "
timeout 8 gz topic -e -t /world/robohand_warehouse/dynamic_pose/info 2>/dev/null | \
  awk '/name: "robohand"/ {f=1} f && /position/ {p=1} p && /x:/ {x=$2} p && /y:/ {y=$2} p && /z:/ {printf "(%s, %s)\n", x, y; exit}'
echo -n "  AMCL: "
timeout 8 ros2 topic echo /amcl_pose --once 2>/dev/null | grep -E '^ *x:|^ *y:' | head -2 | tr '\n' ' '; echo
echo "  nav errors:"
grep -iE 'abort|failed to plan|error_code:2' /tmp/navA.log | tail -3
echo "FINAL2_DONE"
