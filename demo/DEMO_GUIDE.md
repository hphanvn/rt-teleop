# Remote-to-Dataset Teleoperation Demo Guide

A zero-friction, repeatable 90–120 second demo connecting `rt-teleop` (pure C++20 RT stack) to `ros2-play-ground` (`external_sdk.launch.py`) over decoupled UDP (`9000`/`9001`).

---

## 1. Split-Screen Recording Layout (1920x1080 / 2560x1440)

| Left Half (50% Width) | Right Half (50% Width) |
| :--- | :--- |
| **RViz2 + Wrist Camera** (`six_dof_arm.rviz`) | **`operator_client` HUD + Post-Episode Audit** |
| Shows: 6-DoF arm, `/wrist_cam/image_raw` feed, `/external_teleop/workspace_bounds` (AABB + virtual tabletop at `z = 0.05 m`), `/external_teleop/target_pose` (orange axes), `/external_teleop/status_text` | Shows: `CLUTCH`, `WATCHDOG` (`ACTIVE` / `FAULT_STOP` / `REQUIRE_RECLUTCH`), `WORKSPACE` (`OK` / `CLAMPED`), `WAN LINK` RTT/Jitter/Loss, and auto-runs `audit_demo_episode.py` on quit |

---

## 2. Single-Command Launch

### Option A: Hands-Free 45s Choreographed Take (`--demo-script`, Best for Video)
```bash
# WSL2 (with WSLg RViz2):
./demo/run_demo.sh --playground-dir ../ros2-play-ground --wslg --demo-script

# Native Ubuntu X11 (run 'xhost +local:docker' first if using Docker):
./demo/run_demo.sh --playground-dir ../ros2-play-ground --gui --demo-script
```

### Option B: Live Interactive Take (Manual Driving)
```bash
./demo/run_demo.sh --playground-dir ../ros2-play-ground --wslg
```

### Option C: Attach to an Already-Running Playground (or Standalone Mock)
```bash
# Attach to running ros2-play-ground on UDP 9000/9001:
./demo/run_demo.sh --attach-only

# Standalone loopback without ROS 2:
./demo/run_demo.sh --mock --demo-script
```

All runs pre-configure WAN chaos (`--sim-latency-ms 120 --sim-jitter-ms 30 --sim-drop-rate 0.05`), log 500 Hz RT telemetry to `demo/out/latest_telemetry.csv`, publish `/external_teleop/*` RViz markers via `demo/ros2_viz_bridge.py`, record `/joint_states`, `/wrist_cam/image_raw`, and `/external_teleop/status_text` to `demo/out/latest_episode/*.mcap`, and automatically run `demo/audit_demo_episode.py` on exit.

---

## 3. Demo Beats: `--demo-script` vs. Manual Cues

| Beat | `--demo-script` (Automatic) | Manual Driving Keybindings |
| :--- | :--- | :--- |
| **1. Boot & Chaos Teleop** (`0–10 s`) | Auto-clutches at `t=1 s`, executes smooth SE(3) figure-8 under ~140 ms RTT, 30 ms jitter, 5% loss | Press `SPACE` to engage clutch; steer with `W/S/A/D/R/F` (XYZ) + `I/K/J/L/U/O` (RPY) |
| **2. Tabletop Clamping** (`10–18 s`) | Drives down to `z < 0.05 m`; target marker penetrates table while arm clamps at `z = 0.05 m` (`WORKSPACE: CLAMPED`) | Hold `F` (or Down Arrow) to push below `z = 0.05 m`; watch HUD & RViz tabletop turn amber/red |
| **3. WAN Blackout -> Fault** (`18–25 s`) | Cuts UDP mid-motion for 3 s (`t=22–25 s`) -> 250 ms watchdog trips `FAULT_STOP` (smooth ramp to 0) -> `REQUIRE_RECLUTCH` | Press `X` mid-motion to simulate instant WAN blackout; watch `ACTIVE -> FAULT_STOP -> REQUIRE_RECLUTCH` |
| **4. Safe Lock & Recovery** (`25–45 s`) | Resumes packets, proves arm stays locked, releases & re-engages clutch (`IDLE -> ACTIVE`), finishes smoothly | Press `X` to restore link, try moving (locked!), press `SPACE` twice to release & re-clutch |
| **5. Post-Episode Audit** (on exit) | Auto-exits at `45 s`, flushes MCAP bag cleanly, and prints boxed audit report | Press `Q` (or `Ctrl+C`) to stop cleanly and immediately view the audit report |

---

## 4. Troubleshooting Quick Fixes

- **Port `9000` / `9001` / `9100` / `9101` / `9102` already in use:**
  Stop any leftover `robot_daemon`, `operator_client`, or playground container:
  `pkill -f "robot_daemon|operator_client"; docker ps -q --filter "name=rt_teleop_" | xargs -r docker rm -f`
- **RViz2 window does not appear on WSL2 (`--wslg`):**
  Verify `ls /mnt/wslg/.X11-unix` exists inside WSL2 and run `wsl --update` from Windows PowerShell if missing. On native Linux X11 (`--gui`), run `xhost +local:docker` before launching.
- **No MCAP or RViz markers when running `ros2` inside Docker on Windows/WSL2:**
  `ros2-play-ground` uses `network_mode: host` and `ROS_DOMAIN_ID=42`. Ensure `ROS_DOMAIN_ID` matches (default `42`) and `demo/run_demo.sh` is invoked from WSL2 so `127.0.0.1` UDP (`9000`/`9001`/`9102`) is shared between host and container.
- **Re-run audit manually on the last episode:**
  `python3 demo/audit_demo_episode.py`
