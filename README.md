# `teleop-core`

**A standalone, latency-resilient C++20 / CMake teleoperation stack for controlling commercial robot arms over high-latency, lossy WAN links.**

Licensed under **Apache-2.0**. Strictly decoupled from ROS 2 and any simulator: `libs/` and `apps/` contain pure C++20 + CMake with zero `rclcpp` or `ament` dependencies.

---

## Architecture

```mermaid
flowchart LR
    subgraph OP["Operator Workstation (operator_client, 60 Hz)"]
        IN["Keyboard / /dev/input/js0 / Demo"] --> PKT["WanCommandPacket (96 B + CRC32)"]
    end

    PKT -->|"WAN UDP :9100<br/>(lossy, jittery)"| IO

    subgraph EDGE["Robot Edge Runtime (robot_daemon)"]
        IO["Non-RT I/O Thread<br/>(UDP RX/TX, CSV/Bin Logger)"] -->|"SPSC Ring (256)"| RT
        RT["RT Control Thread (500 Hz / 1 kHz)<br/>clock_nanosleep(CLOCK_MONOTONIC)<br/>0 heap allocs, 0 mutexes"] -->|"SPSC Ring (2048)"| IO

        subgraph PIPELINE["RT Control Pipeline"]
            WD["Watchdog<br/>IDLE -> ACTIVE -> FAULT_STOP -> REQUIRE_RECLUTCH"] --> EF["1-Euro Filter<br/>(3D + SO(3))"]
            EF --> CL["Relative SE(3) Clutch<br/>+ Motion Scaling"]
            CL --> WG["WorkspaceGuard<br/>(AABB + Table Z + Reach)"]
            WG --> IK["QP Differential IK<br/>(Chiaverini DLS + Box Limits)"]
            IK --> SM["TrajectorySmoother<br/>(Ruckig / Critically-Damped)"]
        end
    end

    SM -->|"hal::ArmInterface"| DRV["PlaygroundArmDriver / MockArmDriver"]
    DRV -->|"UDP :9000 / :9001<br/>(112 B Cmd / 168 B State)"| SIM["ROS 2 Playground<br/>(external_sdk_bridge) or Real Arm"]
    IO -->|"WAN UDP :9101<br/>(208 B Telemetry)"| OP
```

```text
[operator_client 60Hz] ==(WAN UDP :9100)==> [robot_daemon I/O] --(SPSC)--> [RT Loop 500Hz/1kHz] --(HAL)--> [Arm / Playground :9000]
[operator_client HUD ] <==(WAN UDP :9101)== [robot_daemon I/O] <--(SPSC)-- [Watchdog->1Euro->Clutch->Guard->QPIK->Ruckig] <--(:9001)--+
```

---

## Repository Layout

| Path | Purpose |
| :--- | :--- |
| [`proto/wan_teleop_packet.hpp`](proto/wan_teleop_packet.hpp) | Packed binary WAN UDP structs (`WanCommandPacket` 96 B, `WanTelemetryPacket` 208 B) with IEEE 802.3 CRC-32 |
| [`proto/playground_sdk_protocol.hpp`](proto/playground_sdk_protocol.hpp) | Wire contract for the ROS 2 Playground `external_sdk_bridge` (112 B cmd / 168 B state) |
| [`docs/ROBOT_INTERFACE.md`](docs/ROBOT_INTERFACE.md) | Source-of-truth 6-DoF URDF kinematics, joint/workspace limits, and UDP contract |
| [`libs/hal/arm_interface.hpp`](libs/hal/arm_interface.hpp) | Abstract `ArmInterface` and `GripperInterface` + `SimulatedGripper` |
| [`libs/drivers/playground_driver/`](libs/drivers/playground_driver/playground_arm_driver.hpp) | `PlaygroundArmDriver` (UDP to sim) and `MockArmDriver` (in-process 6-DoF sim) |
| [`libs/transport/spsc_ring_buffer.hpp`](libs/transport/spsc_ring_buffer.hpp) | Wait-free, cache-line-aligned SPSC ring buffer |
| [`libs/transport/udp_socket.hpp`](libs/transport/udp_socket.hpp) | Non-blocking POSIX UDP wrapper + zero-alloc `WanChaosEmitter` |
| [`libs/retargeting/`](libs/retargeting/one_euro_filter.hpp) | `OneEuroFilter` / `OneEuroFilter3D` / `OneEuroOrientationFilter` + `RelativeClutch` |
| [`libs/control/`](libs/control/qp_ik_solver.hpp) | Analytical 6-DoF kinematics, `QpIkSolver` (singularity-damped + pos/vel/acc box QP), `TrajectorySmoother` |
| [`libs/safety/`](libs/safety/watchdog.hpp) | Deterministic `Watchdog` state machine + `WorkspaceGuard` |
| [`apps/robot_daemon/`](apps/robot_daemon/main.cpp) | Headless RT edge runtime (`500 Hz` / `1 kHz`, optional `SCHED_FIFO`, CSV/binary logging) |
| [`apps/operator_client/`](apps/operator_client/main.cpp) | Remote workstation CLI/HUD (keyboard, `/dev/input/js0`, `--demo-figure8`) |
| [`tests/`](tests/test_qp_ik_solver.cpp) | GoogleTest suite (including `EIGEN_RUNTIME_NO_MALLOC` zero-alloc enforcement) |
| [`tools/`](tools/analyze_telemetry.py) | `netem_chaos.sh` (`tc netem`) and `analyze_telemetry.py` (CSV/binary p50/p95/p99/max stats) |

---

## Build & Unit Tests (Linux / WSL2)

Requirements: C++20 compiler (`g++ >= 11` or `clang++ >= 14`), `cmake >= 3.20`, `python3`. Eigen 3.4.0, Ruckig v0.14.0, and GoogleTest v1.14.0 are automatically fetched via `FetchContent` if not installed on the system.

```bash
# Configure & build (with Ruckig online trajectory smoother)
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build -j

# Run all unit tests
ctest --test-dir build --output-on-failure

# Optional: build with the built-in critically-damped smoother (no Ruckig dependency)
cmake -S . -B build-noruckig -DCMAKE_BUILD_TYPE=Release -DTELEOP_USE_RUCKIG=OFF
cmake --build build-noruckig -j
ctest --test-dir build-noruckig --output-on-failure
```

---

## Running `teleop-core`

### 1. Standalone Loopback (No ROS 2 Required)

Terminal 1 (`robot_daemon` with `MockArmDriver` at 1 kHz):
```bash
./build/robot_daemon --driver mock --rate 1000 --log-csv /tmp/teleop.csv
```

Terminal 2 (`operator_client` interactive HUD):
```bash
./build/operator_client --robot-ip 127.0.0.1 --rate 60
```

**Interactive Keybindings:**
- `SPACE`: Toggle clutch engage / release (also clears `REQUIRE_RECLUTCH` on release)
- `W/S`, `A/D`, `R/F`: Translate end-effector `+X/-X`, `+Y/-Y`, `+Z/-Z`
- `I/K`, `J/L`, `U/O`: Pitch, Yaw, Roll
- `G`: Toggle gripper open / close | `M`: Toggle cautious mode (`0.5x` scale) | `+/-`: Adjust motion scale
- `E` / `C`: Trigger E-STOP / Clear fault | `B`: Inject 500 ms link blackout | `Q`: Quit

### 2. Connected to `ros2-play-ground`

1. In `ros2-play-ground`, launch the external UDP bridge:
   ```bash
   make external-sdk WSLG=1   # or GUI=1 / headless
   ```
2. In `teleop-core`, run `robot_daemon` against the playground bridge ports (`9000`/`9001`):
   ```bash
   ./build/robot_daemon --driver playground --robot-ip 127.0.0.1 --rate 500
   ```
3. Run `operator_client` from your workstation:
   ```bash
   ./build/operator_client --robot-ip 127.0.0.1 --demo-figure8
   ```

### 3. 24/7 Edge Server & Browser RViz2 Viewer

Both `ros2-play-ground` (Docker `ros2-playground-24x7`) and `rt-teleop` (`teleop-robot-daemon.service`) auto-deploy on push to `main` via GitHub Actions self-hosted runners:

- **Open the live 3D RViz2 viewer in any browser:** `http://<edge-host-ip>:6080/` (noVNC auto-connect)
- **Control from your local workstation (WSL2 / Linux):**
  ```bash
  ./build/operator_client --robot-ip <edge-host-ip> --demo-figure8
  ```

### 4. WAN Chaos & Telemetry Analysis

Use either the built-in chaos flags (`--chaos-delay-ms 60 --chaos-jitter-ms 15 --chaos-loss 0.025` on each side for ~120 ms RTT, 30 ms jitter, ~5% loss) or Linux `tc netem`:

```bash
sudo ./tools/netem_chaos.sh apply lo
# ... run robot_daemon & operator_client ...
sudo ./tools/netem_chaos.sh clear lo

python3 ./tools/analyze_telemetry.py /tmp/teleop.csv
```

---

## Benchmark Results (WSL2 Ubuntu 22.04, `g++ 11.4.0 -O3`, `MockArmDriver`)

Measured on Windows 11 WSL2 (`SCHED_OTHER`, non-`PREEMPT_RT` kernel). Bare-metal Linux with `PREEMPT_RT` and `--rt-priority 80` (`SCHED_FIFO`) achieves significantly tighter tail jitter.

| Scenario | Rate | Ticks | Loop Period p50 | Jitter p50 / p95 / p99 | Exec Time p50 / p99 | Client RTT p50 / p95 | Watchdog Recovery |
| :--- | :---: | :---: | :---: | :---: | :---: | :---: | :--- |
| **Nominal Loopback** | `1000 Hz` | `4989` | `999.16 us` | `28.57 / 204.72 / 296.17 us` | `44.37 / 251.87 us` | `16.67 / 33.32 ms` | Graceful `ACTIVE -> IDLE` on clean exit (`bad_crc=0`) |
| **WAN Chaos + 450 ms Blackout** (`120 ms` delay, `30 ms` jitter, `5%` loss) | `500 Hz` | `3996` | `1999.90 us` | `49.32 / 196.30 / 306.55 us` | `49.71 / 218.16 us` | `149.98 / 266.50 ms` | `ACTIVE -> FAULT_STOP (13) -> REQUIRE_RECLUTCH (112) -> IDLE -> ACTIVE` |
