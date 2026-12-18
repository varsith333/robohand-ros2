# 🎯 DEMO DAY — 23 Dec 2026 cheat sheet

Everything pre-tested. Run in this order from **PowerShell**.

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
