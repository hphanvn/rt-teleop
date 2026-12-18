# Integrating a Robot Vendor SDK (`teleop-core`)

`teleop-core` is strictly decoupled from any specific robot vendor or simulator. Any 1-to-7 DoF serial arm (or Cartesian-controlled arm) integrates through `hal::ArmInterface`, `hal::RobotProfile`, and `hal::DriverRegistry`.

---

## 1. Two Supported SDK Threading Models

1. **Pull-mode SDKs** (non-blocking state read / command write, e.g. UR `ur_rtde`, Kinova UDP, Modbus/EtherCAT PDOs, `PlaygroundArmDriver`):
   - Implement `hal::ArmInterface::read_state()` and `write_command()` directly.
   - `RtControlLoop` drives the fixed-rate `clock_nanosleep` loop (`500 Hz` / `1000 Hz`).

2. **Callback-owned SDKs** (vendor SDK owns its 1 kHz RT thread, e.g. `libfranka` `robot.control(callback)`, KUKA FRI):
   - Embed `hal::CallbackArmBridge` inside your `ArmInterface` implementation.
   - Inside the vendor RT callback: call `bridge_.publish_state_from_sdk(state)` and `bridge_.read_command_from_sdk(cmd, now_ns)`.
   - Inside `ArmInterface::read_state()` / `write_command()`: delegate to `bridge_.read_state(...)` / `bridge_.write_command(...)`.
   - Zero mutexes and zero heap allocations on either RT thread.

---

## 2. Exposing Robot Geometry, Capabilities, & Paired Gripper

Override `ArmInterface::profile()` to inject your robot's exact hardware parameters at runtime:

- **Kinematics**: `dof` (`1..7`), per-joint `LinkOriginSpec` (`xyz`, `rpy`, `axis`, `is_prismatic`), `ee_offset`, `base_mount` (for rotated or wall/ceiling mounts), and `ready_pose` (null-space posture target for 7-DoF redundancy).
- **Limits & Safety**: `JointLimits` (`q_min`, `q_max`, `dq_max`, `ddq_max`, `dddq_max`) and `WorkspaceBoundsSpec` (`min_bound`, `max_bound`, `virtual_table_z`, `max_reach_radius`, `shoulder_origin`, slew limits).
- **Capabilities (`ArmCapabilities`)**:
  - Joint-level (`supports_joint_position` / `supports_joint_velocity`): `RtControlLoop` runs `QpIkSolver` + `TrajectorySmoother`.
  - Cartesian-only (`supports_cartesian_pose` / `supports_cartesian_twist` with joint flags `false`): `RtControlLoop` bypasses IK and streams `WorkspaceGuard`-clamped Cartesian targets directly.
  - `has_fault_recovery`: enables `ArmInterface::clear_fault()` when the operator sends reset (`kFlagResetFault`).
  - `preferred_rate_hz`: used automatically by `robot_daemon` when `--rate` is omitted.
- **Paired Gripper**: override `ArmInterface::paired_gripper()` to return your vendor gripper implementing `hal::GripperInterface` (or `nullptr` to use `SimulatedGripper`).

---

## 3. Registering & Building a Vendor Driver

1. Create `libs/drivers/<vendor>_driver/` implementing `hal::ArmInterface` and registering via `hal::DriverRegistry::instance().register_driver("<vendor>", factory)`.
2. Guard the target in `CMakeLists.txt` with an optional flag (e.g., `option(TELEOP_WITH_FRANKA ... OFF)`), just like `TELEOP_WITH_PLAYGROUND`.
3. Run `robot_daemon` with either CLI flags or a config file:
   ```bash
   ./build/robot_daemon --robot-config configs/generic_7dof.conf
   ./build/robot_daemon --driver <vendor> --driver-opt robot_ip=<robot-ip>
   ```
4. Validate your driver against `tests/test_hal_conformance.cpp` (disconnected safety, NaN/limit sanitization, `EIGEN_RUNTIME_NO_MALLOC` zero-alloc enforcement).
