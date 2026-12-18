#!/bin/bash
source /opt/ros/lyrical/setup.bash
source ~/robohand_ws/install/setup.bash
# 1. dashboard serves the demo UI   2. AUTO starts the mission
# 3. state shows running + mode auto   4. second start is refused (409)
echo "=== page ==="
curl -s -m 5 http://localhost:8080/ > /tmp/page.html
grep -oE 'Demo &mdash; AUTO runs the mission|id="bx"|id="cy"|missionState|AUTO &#9654;' /tmp/page.html

echo "=== start mission (defaults B 1.5 -1.0 -> C 3.0 -2.0) ==="
curl -s -m 5 -X POST http://localhost:8080/api/mission -H 'Content-Type: application/json' -d '{}'
echo
sleep 6
echo "=== state ==="
curl -s -m 5 http://localhost:8080/api/state
echo
echo "=== second start (expect 409) ==="
curl -s -m 5 -o /dev/null -w '%{http_code}\n' -X POST http://localhost:8080/api/mission -H 'Content-Type: application/json' -d '{}'
echo "=== bad coords (expect 400) ==="
curl -s -m 5 -o /dev/null -w '%{http_code}\n' -X POST http://localhost:8080/api/mission -H 'Content-Type: application/json' -d '{"bx":"abc"}'
echo "=== mode ==="
timeout 3 ros2 topic echo /robot_mode --once 2>/dev/null
echo "=== mission log head ==="
head -6 /tmp/rc_mission.log 2>/dev/null
