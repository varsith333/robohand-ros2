#!/bin/bash
# Stop the detached sim started by sim_up.sh.
bash -c "pkill -f 'sim.launch.py'; pkill -f 'gz sim'; pkill -f gzserver; pkill -f ros_gz; pkill -f 'ros2 launch robohand'" 2>/dev/null
sleep 2
echo "SIM_DOWN"
