#!/bin/bash
# Who owns :8080, how many rc_web stacks exist, does _tick publish at all?
source /opt/ros/lyrical/setup.bash
source ~/robohand_ws/install/setup.bash
echo "=== rc processes ==="
pgrep -af 'rc.launch|mode_manager|rc_web' | grep -v pgrep
echo "=== listener on 8080 ==="
ss -tlnp 2>/dev/null | grep 8080
fuser 8080/tcp 2>&1
echo "=== make sure manual, then POST cmd and watch cmd_vel ==="
timeout 6 ros2 topic pub --once /robot_mode_set std_msgs/msg/String '{data: manual}' > /dev/null 2>&1
sleep 2
timeout 5 ros2 topic echo /diff_drive_controller/cmd_vel --field twist.linear.x > /tmp/cv2.txt 2>&1 &
CE=$!
sleep 1
curl -s -m 3 -X POST http://localhost:8080/api/cmd -H 'Content-Type: application/json' -d '{"x":0.2,"z":0.0}'
echo " <- cmd POST"
wait $CE
echo "cmd_vel samples:"
cat /tmp/cv2.txt
echo "=== rc log tail ==="
tail -6 /tmp/rcT.log
echo PROBE2_DONE
