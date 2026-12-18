#!/bin/bash
# Sync + build WITHOUT touching the running sim (for iterative testing).
cp -r /mnt/c/Users/Varsith.S/OneDrive/Desktop/opencode/robohand_ws/src/. ~/robohand_ws/src/
find ~/robohand_ws/src -name __pycache__ -type d -exec rm -rf {} + 2>/dev/null || true
find ~/robohand_ws/src -name '*.py' -exec chmod +x {} +
source /opt/ros/lyrical/setup.bash
cd ~/robohand_ws && colcon build --symlink-install 2>&1 | tail -2
echo SYNC_ONLY_DONE
