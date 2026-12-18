#!/bin/bash
# Drive via web API: confirm cmd_vel flows and the 0.8 s dead-man stops it.
source /opt/ros/lyrical/setup.bash
source ~/robohand_ws/install/setup.bash
timeout 6 ros2 topic pub --once /robot_mode_set std_msgs/msg/String '{data: manual}' > /dev/null 2>&1
sleep 2
echo "=== cmd_vel samples for 4 s (cmd at t=1s, then silence -> dead-man) ==="
timeout 4 ros2 topic echo /diff_drive_controller/cmd_vel --field twist.linear.x > /tmp/cv3.txt 2>&1 &
CE=$!
sleep 1
for i in 1 2 3; do
  curl -s -m 2 -X POST http://localhost:8080/api/cmd -H 'Content-Type: application/json' -d '{"x":0.15,"z":0.0}' > /dev/null
  sleep 0.3
done
echo "  (3 cmds sent)"
wait $CE
echo "samples:"
cat /tmp/cv3.txt
echo "=== state after dead-man ==="
curl -s -m 3 http://localhost:8080/api/state; echo
echo "=== rc log (auto-stop lines) ==="
grep -E 'auto-stop|mode request' /tmp/rcT.log | tail -5
echo DRIVE_TEST_DONE
