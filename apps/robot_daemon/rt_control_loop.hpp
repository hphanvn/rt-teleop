#pragma once

#include <array>
#include <atomic>
#include <cstdint>

#include "control/kinematics.hpp"
#include "control/qp_ik_solver.hpp"
#include "control/smoother.hpp"
#include "hal/arm_interface.hpp"
#include "retargeting/one_euro_filter.hpp"
#include "retargeting/relative_clutch.hpp"
#include "safety/watchdog.hpp"
#include "safety/workspace_guard.hpp"
#include "transport/spsc_ring_buffer.hpp"
#include "wan_teleop_packet.hpp"

namespace teleop::daemon
{

struct StampedWanCommand
{
  proto::WanCommandPacket pkt{};
  uint64_t rx_time_ns{0U};
};

struct TelemetryRecord
{
  uint64_t tick{0U};
  uint64_t robot_time_ns{0U};
  uint64_t echoed_operator_time_ns{0U};
  uint32_t last_cmd_seq{0U};
  uint8_t watchdog_state{0U};
  uint8_t robot_status{0U};
  uint8_t workspace_clamped{0U};
  uint8_t singularity_damped{0U};
  float loop_period_us{0.0F};
  float loop_jitter_us{0.0F};
  float exec_time_us{0.0F};
  float gripper_pos{0.0F};
  std::array<double, 3> ee_pos{};
  std::array<double, 4> ee_quat{1.0, 0.0, 0.0, 0.0};
  std::array<double, hal::kMaxJoints> q{};
  std::array<double, hal::kMaxJoints> dq{};
  uint8_t dof{6U};
  std::array<uint8_t, 7> reserved{};
};

static_assert(sizeof(TelemetryRecord) == 224U, "TelemetryRecord size mismatch with analyze_telemetry.py");

struct VizSnapshot
{
  uint64_t robot_time_ns{0U};
  uint64_t echoed_operator_time_ns{0U};
  std::array<double, 3> ee_pos{};
  std::array<double, 4> ee_quat{1.0, 0.0, 0.0, 0.0};
  std::array<double, 3> desired_pos{};
  std::array<double, 4> desired_quat{1.0, 0.0, 0.0, 0.0};
  float loop_jitter_us{0.0F};
  float gripper_pos{0.0F};
  uint8_t watchdog_state{0U};
  uint8_t workspace_clamped{0U};
  uint8_t clutch_engaged{0U};
  uint8_t singularity_damped{0U};
};

/// Deterministic fixed-rate RT control loop (zero heap allocations, zero mutexes).
/// Configures kinematics, limits, workspace bounds, and control mode from ArmInterface::profile().
class RtControlLoop
{
public:
  RtControlLoop(
    hal::ArmInterface & arm,
    hal::GripperInterface & gripper,
    int rate_hz,
    uint64_t watchdog_timeout_ns,
    int rt_priority) noexcept;

  /// Initialize internal control state from current arm measurements.
  /// Must be called once before calling step_once() manually (run() calls it automatically).
  void prepare(uint64_t now_ns) noexcept;

  /// Execute a single deterministic control tick (zero allocations, zero locks).
  void step_once(
    uint64_t tick_start_ns,
    double period_us,
    double jitter_us) noexcept;

  /// Run until `stop_flag` becomes true. Must be executed on the dedicated RT thread.
  void run(std::atomic<bool> & stop_flag) noexcept;

  transport::SpscRingBuffer<StampedWanCommand, 256U> & cmd_ring() noexcept { return cmd_ring_; }
  transport::SpscRingBuffer<TelemetryRecord, 2048U> & telemetry_ring() noexcept
  {
    return telemetry_ring_;
  }
  transport::SpscRingBuffer<VizSnapshot, 256U> & viz_ring() noexcept
  {
    return viz_ring_;
  }
  [[nodiscard]] const safety::WorkspaceConfig & workspace_config() const noexcept
  {
    return workspace_guard_.config();
  }

  [[nodiscard]] bool rt_sched_active() const noexcept { return rt_sched_active_.load(); }
  [[nodiscard]] uint64_t total_ticks() const noexcept { return total_ticks_.load(); }
  [[nodiscard]] uint64_t overrun_count() const noexcept { return overrun_count_.load(); }
  [[nodiscard]] std::size_t dof() const noexcept { return dof_; }

private:
  hal::ArmInterface & arm_;
  hal::GripperInterface & gripper_;
  int rate_hz_{500};
  int rt_priority_{0};
  std::size_t dof_{6U};

  control::ArmKinematics kinematics_;
  control::QpIkSolver ik_solver_{};
  control::TrajectorySmoother smoother_;
  retargeting::OneEuroFilter3D pos_filter_{retargeting::OneEuroConfig{2.5, 0.08, 1.0}};
  retargeting::OneEuroOrientationFilter rot_filter_{retargeting::OneEuroConfig{2.5, 0.08, 1.0}};
  retargeting::RelativeClutch clutch_{};
  safety::Watchdog watchdog_{};
  safety::WorkspaceGuard workspace_guard_;

  transport::SpscRingBuffer<StampedWanCommand, 256U> cmd_ring_{};
  transport::SpscRingBuffer<TelemetryRecord, 2048U> telemetry_ring_{};
  transport::SpscRingBuffer<VizSnapshot, 256U> viz_ring_{};

  // Per-tick state persisted across step_once() calls.
  bool prepared_{false};
  control::JointVec q_cmd_{control::JointVec::Zero()};
  control::JointVec dq_cmd_{control::JointVec::Zero()};
  control::JointVec q_nominal_{control::JointVec::Zero()};
  retargeting::PoseSE3 prev_guarded_pose_{};
  StampedWanCommand latest_cmd_{};
  bool has_cmd_{false};
  uint32_t last_cmd_seq_{0U};
  uint64_t echoed_op_time_ns_{0U};
  float gripper_target_{0.0F};
  float motion_scale_{1.0F};
  bool clutch_req_{false};
  bool cautious_mode_{false};
  safety::WatchdogState prev_wd_state_{safety::WatchdogState::IDLE};
  uint64_t tick_{0U};

  std::atomic<bool> rt_sched_active_{false};
  std::atomic<uint64_t> total_ticks_{0U};
  std::atomic<uint64_t> overrun_count_{0U};
};

}  // namespace teleop::daemon
