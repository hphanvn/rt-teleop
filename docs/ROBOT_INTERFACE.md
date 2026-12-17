# Robot Interface Contract (`ros2-play-ground` <-> `teleop-core`)

This document is the source-of-truth hardware & UDP protocol contract between `teleop-core` and the external robot controller (`ros2-play-ground`, `external_sdk_bridge`).

---

## 1. Kinematic Chain (`six_dof_arm.urdf.xacro`)

All frames are right-handed (`+X` forward, `+Y` left, `+Z` up) relative to `base_link`.

| Joint | Parent -> Child | Origin Offset `(x, y, z)` [m] | Axis | Lower [rad] | Upper [rad] | Vel Limit [rad/s] | Effort [Nm] |
| :--- | :--- | :--- | :--- | :---: | :---: | :---: | :---: |
| `joint1` | `base_link` -> `link1` | `(0.00, 0.00, 0.12)` | `(0, 0, 1)` | `-2.80` | `+2.80` | `2.0` | `100.0` |
| `joint2` | `link1` -> `link2` | `(0.00, 0.00, 0.10)` | `(0, 1, 0)` | `-1.57` | `+1.57` | `2.0` | `100.0` |
| `joint3` | `link2` -> `link3` | `(0.00, 0.00, 0.35)` | `(0, 1, 0)` | `-2.20` | `+2.20` | `2.5` | `80.0` |
| `joint4` | `link3` -> `link4` | `(0.20, 0.00, 0.00)` | `(1, 0, 0)` | `-2.80` | `+2.80` | `3.0` | `50.0` |
| `joint5` | `link4` -> `link5` | `(0.15, 0.00, 0.00)` | `(0, 1, 0)` | `-2.00` | `+2.00` | `3.0` | `40.0` |
| `joint6` | `link5` -> `link6` | `(0.10, 0.00, 0.00)` | `(1, 0, 0)` | `-3.14` | `+3.14` | `3.5` | `30.0` |
| `ee_fixed_joint` | `link6` -> `ee_link` | `(0.08, 0.00, 0.00)` | Fixed | — | — | — | — |

- **Zero-pose end-effector (`q = 0`)**: `x = 0.20 + 0.15 + 0.10 + 0.08 = 0.53 m`, `y = 0.0 m`, `z = 0.12 + 0.10 + 0.35 = 0.57 m`, orientation `Identity`.
- **Ready pose**: `q = [0.0, 0.25, -0.35, 0.0, 0.55, 0.0]` rad.
- **Singular pose**: `q = [0.0, 0.0, -1.55, 0.0, 0.01, 0.0]` rad.

---

## 2. Workspace & Safety Limits (`base_link` frame)

- **Cartesian bounding box** (`safety_params.yaml`):
  - `x in [0.15, 0.75]` m
  - `y in [-0.45, 0.45]` m
  - `z in [0.05, 0.85]` m
- **Virtual table plane**: `z >= 0.05` m above `base_link` origin (in Gazebo `teleop_arena.sdf`, both the robot pedestal top and the worktable top sit at `z_world = 0.78 m`, so `z_base_link = 0.0 m` is the tabletop).
- **Spherical reach**: shoulder origin at `(0.0, 0.0, 0.22)` m; maximum reach radius `0.92` m.

---

## 3. UDP Wire Protocol (`playground_sdk_protocol.hpp`)

All integers and IEEE-754 doubles are little-endian, packed (`#pragma pack(push, 1)`).

- **Magic**: `0x50475344` (`"PGSD"`)
- **Version**: `1`
- **Default Ports**:
  - Commands (`teleop-core` -> `external_sdk_bridge`): UDP `9000`
  - State (`external_sdk_bridge` -> `teleop-core`): UDP `9001`

### 3.1 `RobotCommandPacket` (112 bytes, Port 9000)

| Offset | Size | Field | Description |
| :---: | :---: | :--- | :--- |
| `0` | `4` | `magic` | `0x50475344U` |
| `4` | `2` | `version` | `1` |
| `6` | `1` | `cmd_mode` | `0 = HOLD`, `1 = POSITION`, `2 = VELOCITY` |
| `7` | `1` | `reserved` | `0` |
| `8` | `4` | `seq_num` | Strictly increasing per active session |
| `12` | `4` | `reserved2` | `0` |
| `16` | `48` | `q_target[6]` | Joint position targets [rad] |
| `64` | `48` | `dq_target[6]` | Joint velocity targets [rad/s] |

### 3.2 `RobotStatePacket` (168 bytes, Port 9001)

| Offset | Size | Field | Description |
| :---: | :---: | :--- | :--- |
| `0` | `4` | `magic` | `0x50475344U` |
| `4` | `2` | `version` | `1` |
| `6` | `1` | `robot_mode` | `0 = IDLE`, `1 = EXTERNAL_CONTROL_ACTIVE`, `2 = LIMIT_VIOLATION` |
| `7` | `1` | `reserved` | `0` |
| `8` | `8` | `timestamp_ns` | `CLOCK_MONOTONIC` timestamp [ns] |
| `16` | `4` | `seq_num` | Monotonic state packet sequence |
| `20` | `4` | `reserved2` | `0` |
| `24` | `48` | `q[6]` | Measured joint positions [rad] |
| `72` | `48` | `dq[6]` | Measured joint velocities [rad/s] |
| `120` | `48` | `tau[6]` | Measured joint efforts [Nm] |

### 3.3 Bridge State & Watchdog Semantics (`BridgeCore`)

- **Monotonic sequence filtering**: While active, packets with `int32_t(seq_num - last_seq) <= 0` are dropped. Sending `HOLD` or letting the 500 ms bridge watchdog expire resets `robot_mode` to `IDLE` and clears `has_seq_`, allowing a reconnecting client to restart at `seq_num = 1`.
- **Limit guard**: Any non-finite target or out-of-bounds joint position/velocity (tolerance `1e-6`) transitions `robot_mode` to `LIMIT_VIOLATION` and holds the last valid joint target.

---

## 4. Launching the Playground Bridge

In the `ros2-play-ground` repository:

```bash
make external-sdk          # headless ros2_control + UDP bridge (9000/9001)
make external-sdk GUI=1    # with RViz2 visualization (X11)
make external-sdk WSLG=1   # with RViz2 visualization (Windows 11 WSLg)
```
