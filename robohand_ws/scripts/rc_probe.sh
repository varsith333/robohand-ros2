#!/bin/bash
# Live probe: does rc_web's 20 Hz _tick consume HTTP requests?
source /opt/ros/lyrical/setup.bash
source ~/robohand_ws/install/setup.bash

echo "=== echo cmd_vel for 4 s while POSTing a cmd ==="
timeout 4 ros2 topic echo /diff_drive_controller/cmd_vel --field twist.linear.x > /tmp/cv_probe.txt 2>&1 &
CE=$!
sleep 1
curl -s -m 3 -X POST http://localhost:8080/api/cmd -H 'Content-Type: application/json' -d '{"x":0.2,"z":0.0}'
echo " <- cmd POST"
wait $CE
echo "cmd_vel samples received:"
cat /tmp/cv_probe.txt

echo "=== POST mode auto, then watch rc log for 3 s ==="
before=$(wc -l < /tmp/rcT.log)
curl -s -m 3 -X POST http://localhost:8080/api/mode -H 'Content-Type: application/json' -d '{"mode":"auto"}'
echo " <- mode POST"
sleep 3
echo "new rc log lines:"
tail -n +$((before + 1)) /tmp/rcT.log
echo "=== current /robot_mode ==="
timeout 6 ros2 topic echo /robot_mode --once 2>/dev/null | grep data
echo PROBE_DONE
