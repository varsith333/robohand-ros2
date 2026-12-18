#!/bin/bash
# Keyboard teleop test v3: start rc_teleop in a pty, WAIT for it to init,
# then feed arrow keys; verify cmd_vel flows in manual and not in auto.
source /opt/ros/lyrical/setup.bash
source ~/robohand_ws/install/setup.bash

timeout 6 ros2 topic pub --once /robot_mode_set std_msgs/msg/String '{data: manual}' > /dev/null 2>&1
sleep 2

echo "=== MANUAL mode ==="
timeout 8 ros2 topic echo /diff_drive_controller/cmd_vel --field twist.linear.x > /tmp/cvk.txt 2>&1 &
CE=$!
# 3 s warm-up (teleop needs ~1-2 s to claim the TTY), then hold keys 1.5 s
( sleep 3; printf '\033[C\033[A'; sleep 1.5; printf 'q'; sleep 1.5 ) | \
  script -q -c "ros2 run robohand_control rc_teleop.py" /dev/null > /tmp/teleop_out.txt 2>&1
wait $CE
echo "cmd_vel samples (expect non-zero):"
grep -v '^---' /tmp/cvk.txt | grep -v '^$' | head -8

echo "=== AUTO mode: same keys must publish nothing ==="
timeout 6 ros2 topic pub --once /robot_mode_set std_msgs/msg/String '{data: auto}' > /dev/null 2>&1
sleep 2
timeout 7 ros2 topic echo /diff_drive_controller/cmd_vel --field twist.linear.x > /tmp/cvk2.txt 2>&1 &
CE2=$!
( sleep 3; printf '\033[A'; sleep 1.5; printf 'q'; sleep 1.5 ) | \
  script -q -c "ros2 run robohand_control rc_teleop.py" /dev/null > /dev/null 2>&1
wait $CE2
echo "cmd_vel samples in auto (expect none):"
grep -v '^---' /tmp/cvk2.txt | grep -v '^$' | head -8

timeout 6 ros2 topic pub --once /robot_mode_set std_msgs/msg/String '{data: manual}' > /dev/null 2>&1
echo "=== teleop banner ==="
head -8 /tmp/teleop_out.txt
echo TELEOP_TEST_DONE
