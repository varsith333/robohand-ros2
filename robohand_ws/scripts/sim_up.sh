#!/bin/bash
# Start Gazebo + controllers DETACHED (survives this script exiting) so
# iterative tests don't need a full restart. Kill with sim_down.sh.
source /opt/ros/lyrical/setup.bash
source ~/robohand_ws/install/setup.bash

bash -c "pkill -f 'sim.launch.py'; pkill -f 'gz sim'; pkill -f gzserver; pkill -f ros_gz; pkill -f 'ros2 launch robohand'" 2>/dev/null
sleep 3

setsid nohup ros2 launch robohand_gazebo sim.launch.py > /tmp/simI.log 2>&1 < /dev/null &
disown

ok=0
for i in $(seq 1 50); do
  n=$(timeout 6 ros2 control list_controllers 2>/dev/null | grep -c active)
  if [ "$n" -ge 4 ]; then ok=1; break; fi
  sleep 2
done
if [ "$ok" = "1" ]; then echo "SIM_UP (4 controllers)"; else echo "SIM_FAIL"; tail -25 /tmp/simI.log; fi
