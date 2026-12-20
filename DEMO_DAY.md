# 🎯 DEMO DAY — 23 Dec 2026 cheat sheet

Everything pre-tested. Run in this order from **PowerShell**.

## 🌐 Share with judges (works right now, no setup)
**Website:** https://varsith333.github.io/robohand-ros2/
**Repo:** https://github.com/varsith333/robohand-ros2
**QR code:** `docs/qr_card.png` (print it — or https://varsith333.github.io/robohand-ros2/qr.png)

The site has the project overview + an interactive browser demo (click-to-drive,
LiDAR detour) that anyone can play on phone/laptop — independent of the sim,
so it never fails. Point judges to it while Gazebo boots.

## 0. Instant preview (no ROS needed — run FIRST while Gazebo boots)
```powershell
python C:\Users\Varsith.S\OneDrive\Desktop\opencode\robohand_ws\preview\robohand_preview.py
```
Top-down LiDAR sim in a plain window: **click the map = set destination B**, robot
drives there and detours around crates (watch the red rays); `WASD` manual,
`SPACE` gripper, `T` cargo, `R` reset, `ESC` quit. Great opener for judges and a
zero-dependency fallback if the full sim is slow — while it runs, continue with step 1.

## 1. Gazebo + Nav2 + dashboard (wait for `########## READY ##########`)
```powershell
wsl -u varsith bash "/mnt/c/Users/Varsith.S/OneDrive/Desktop/opencode/robohand_ws/scripts/sim_ready.sh"
```

## 2. RViz live-LiDAR window (appears on the Windows desktop)
```powershell
wsl -u varsith bash "/mnt/c/Users/Varsith.S/OneDrive/Desktop/opencode/robohand_ws/scripts/rviz_view.sh"
```
Expect: `RVIZ_UP - the LiDAR window should be on your desktop`

## 3. Dashboard
```
http://localhost:8080
```

---

## The two demos

**A→B drive with LiDAR detour** (RViz shows the yellow path re-route):
```powershell
wsl -u varsith bash -c "source /opt/ros/lyrical/setup.bash; source ~/robohand_ws/install/setup.bash; ros2 run robohand_control route_demo.py 3.0 -2.0 --ros-args -p use_sim_time:=true"
```

**Full pick → carry → place** (click **AUTO ▶** on the dashboard, or):
```powershell
wsl -u varsith bash -c "curl -s -X POST http://localhost:8080/api/mission -H 'Content-Type: application/json' -d '{}'"
```

## Manual mode (drive + arm/gripper from dashboard or keyboard)
- Dashboard MANUAL button → hold-to-drive pad, OPEN/CLOSE gripper, arm pose buttons
- Keyboard: `w a s d` drive, `o`/`g` gripper, `1-6` arm poses, `m`/`a` mode, `q` quit

## If something breaks
```powershell
# hard reset of everything (kills zombies, syncs, rebuilds) then rerun steps 1-3
wsl -u varsith bash "/mnt/c/Users/Varsith.S/OneDrive/Desktop/opencode/robohand_ws/scripts/full_restart.sh"
```
* Mission status: `wsl -u varsith bash -c "curl -s http://localhost:8080/api/state"`
* Logs: `/tmp/rcR.log` (RC stack), `/tmp/navR.log` (Nav2), `/tmp/simR.log` (Gazebo), `/tmp/rviz.log`, `/tmp/rc_mission.log`

## Verified test status (18 Dec 2026)
- ✅ grasp test, full pick→carry→deliver mission, dynamic disturbance detour
- ✅ web dashboard + keyboard teleop + manual arm/gripper controls
- ✅ AUTO-button mission B→C via `/api/mission` (box delivered 0.22 m from C)
- ✅ RViz LiDAR view (`QT_QPA_PLATFORM=xcb` fix, ros2/rviz#1245)
