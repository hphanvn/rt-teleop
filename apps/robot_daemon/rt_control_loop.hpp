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
  std::array<double, 6> q{};
  std::array<double, 6> dq{};
};

/// Deterministic fixed-rate RT control loop (zero heap allocations, zero mutexes).
class RtControlLoop
{
public:
  RtControlLoop(
    hal::ArmInterface & arm,
    hal::GripperInterface & gripper,
    int rate_hz,
    uint64_t watchdog_timeout_ns,
    int rt_priority) noexcept;

  /// Run until `stop_flag` becomes true. Must be executed on the dedicated RT thread.
  void run(std::atomic<bool> & stop_flag) noexcept;

  transport::SpscRingBuffer<StampedWanCommand, 256U> & cmd_ring() noexcept { return cmd_ring_; }
  transport::SpscRingBuffer<TelemetryRecord, 2048U> & telemetry_ring() noexcept
  {
    return telemetry_ring_;
  }

  [[nodiscard]] bool rt_sched_active() const noexcept { return rt_sched_active_.load(); }
  [[nodiscard]] uint64_t total_ticks() const noexcept { return total_ticks_.load(); }
  [[nodiscard]] uint64_t overrun_count() const noexcept { return overrun_count_.load(); }

private:
  hal::ArmInterface & arm_;
  hal::GripperInterface & gripper_;
  int rate_hz_{500};
  int rt_priority_{0};

  control::ArmKinematics kinematics_{control::ArmKinematics::playground_six_dof()};
  control::QpIkSolver ik_solver_{};
  control::TrajectorySmoother smoother_;
  retargeting::OneEuroFilter3D pos_filter_{retargeting::OneEuroConfig{2.5, 0.08, 1.0}};
  retargeting::OneEuroOrientationFilter rot_filter_{retargeting::OneEuroConfig{2.5, 0.08, 1.0}};
  retargeting::RelativeClutch clutch_{};
  safety::Watchdog watchdog_{};
  safety::WorkspaceGuard workspace_guard_{};

  transport::SpscRingBuffer<StampedWanCommand, 256U> cmd_ring_{};
  transport::SpscRingBuffer<TelemetryRecord, 2048U> telemetry_ring_{};

  std::atomic<bool> rt_sched_active_{false};
  std::atomic<uint64_t> total_ticks_{0U};
  std::atomic<uint64_t> overrun_count_{0U};
};

}  // namespace teleop::daemon
