#!/bin/bash
# Test the manual arm/gripper controls end to end.
source /opt/ros/lyrical/setup.bash
source ~/robohand_ws/install/setup.bash

echo "=== 1. gripper OPEN via API (manual mode) ==="
timeout 6 ros2 topic echo /joint_states --field position > /tmp/js_before.txt 2>&1 &
JE=$!
curl -s -m 3 -X POST http://localhost:8080/api/manip -H 'Content-Type: application/json' -d '{"cmd":"gripper_open"}'; echo
sleep 4
kill $JE 2>/dev/null
echo "=== 2. gripper CLOSE ==="
curl -s -m 3 -X POST http://localhost:8080/api/manip -H 'Content-Type: application/json' -d '{"cmd":"gripper_close"}'; echo
sleep 4
echo "=== 3. arm STOW -> FLOOR (via API) ==="
curl -s -m 3 -X POST http://localhost:8080/api/manip -H 'Content-Type: application/json' -d '{"cmd":"arm_floor"}'; echo
sleep 6
curl -s -m 3 -X POST http://localhost:8080/api/manip -H 'Content-Type: application/json' -d '{"cmd":"arm_stow"}'; echo
sleep 5
echo "=== 4. bad command (expect 400) ==="
curl -s -m 3 -o /dev/null -w '%{http_code}\n' -X POST http://localhost:8080/api/manip -H 'Content-Type: application/json' -d '{"cmd":"arm_spin"}'
echo "=== 5. AUTO mode gating (expect 409) ==="
curl -s -m 3 -X POST http://localhost:8080/api/mode -H 'Content-Type: application/json' -d '{"mode":"auto"}' > /dev/null
sleep 3
curl -s -m 3 -o /dev/null -w '%{http_code}\n' -X POST http://localhost:8080/api/manip -H 'Content-Type: application/json' -d '{"cmd":"arm_stow"}'
curl -s -m 3 -X POST http://localhost:8080/api/mode -H 'Content-Type: application/json' -d '{"mode":"manual"}' > /dev/null
sleep 2
echo "=== 6. manip_server log ==="
grep -E 'manip ->|gripper|arm \[|refused' /tmp/rcT.log | tail -12
echo MANIP_TEST_DONE
