#!/bin/bash
# Debug: what does gz topic actually print, and does the awk+regex parse work?
source /opt/ros/lyrical/setup.bash
source ~/robohand_ws/install/setup.bash

echo "===== raw output (3 s capture) ====="
timeout 3 gz topic -e -t /world/robohand_warehouse/dynamic_pose/info > /tmp/gt_raw.txt 2>/dev/null
echo "bytes: $(wc -c < /tmp/gt_raw.txt)"
head -25 /tmp/gt_raw.txt

echo "===== awk early-exit test ====="
timeout 5 gz topic -e -t /world/robohand_warehouse/dynamic_pose/info | \
  awk '/name: "robohand"/ {f=1; print; next} f {print; if (/w:/) exit}' | head -12

echo "===== python parse test ====="
python3 - << 'EOF'
import re, subprocess
POSE_TOPIC = '/world/robohand_warehouse/dynamic_pose/info'
name = 'robohand'
awk = (f'/name: "{name}"/ {{f=1; print; next}} '
       'f {print; if (/w:/) exit}')
cmd = f"timeout 5 gz topic -e -t {POSE_TOPIC} | awk '{awk}'"
try:
    out = subprocess.run(['bash', '-c', cmd],
                         capture_output=True, text=True, timeout=7)
    print('rc=', out.returncode, 'stderr=', out.stderr[:200])
    print('stdout bytes=', len(out.stdout))
    print(repr(out.stdout[:300]))
    pb = re.search(r'position\s*\{(.*?)\}', out.stdout, re.S)
    ob = re.search(r'orientation\s*\{(.*?)\}', out.stdout, re.S)
    print('pb=', bool(pb), 'ob=', bool(ob))
except Exception as e:
    print('EXC', e)
EOF
