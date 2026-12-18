#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>

#include "hal/arm_interface.hpp"

namespace teleop::drivers
{

/// In-process RT-safe N-DoF simulated arm driver implementing hal::ArmInterface.
/// Completely independent of any vendor SDK or ROS 2 playground protocol.
class MockArmDriver final : public hal::ArmInterface
{
public:
  explicit MockArmDriver(const hal::RobotProfile & profile = hal::make_generic_six_dof_profile())
  : profile_(profile)
  {
    profile_.dof = std::clamp<std::size_t>(profile_.dof, 1U, hal::kMaxJoints);
    profile_.limits.dof = profile_.dof;
    for (std::size_t i = 0U; i < profile_.dof; ++i) {
      q_[i] = std::clamp(
        profile_.ready_pose[i], profile_.limits.q_min[i], profile_.limits.q_max[i]);
      q_target_[i] = q_[i];
    }
  }

  bool connect() override
  {
    connected_ = true;
    status_ = hal::RobotStatus::IDLE;
    last_step_ns_ = 0U;
    return true;
  }

  void disconnect() override
  {
    connected_ = false;
    status_ = hal::RobotStatus::DISCONNECTED;
  }

  [[nodiscard]] bool is_connected() const noexcept override { return connected_; }
  [[nodiscard]] std::size_t dof() const noexcept override { return profile_.dof; }
  [[nodiscard]] const hal::JointLimits & limits() const noexcept override { return profile_.limits; }
  [[nodiscard]] const hal::RobotProfile & profile() const noexcept override { return profile_; }

  bool clear_fault() noexcept override
  {
    if (connected_ && (status_ == hal::RobotStatus::FAULT ||
      status_ == hal::RobotStatus::LIMIT_VIOLATION))
    {
      status_ = hal::RobotStatus::IDLE;
    }
    return true;
  }

  bool read_state(hal::JointState & out_state, uint64_t now_ns) noexcept override
  {
    if (!connected_) {
      out_state.status = hal::RobotStatus::DISCONNECTED;
      return false;
    }
    if (last_step_ns_ != 0U && now_ns > last_step_ns_) {
      const double dt = std::min(0.05, static_cast<double>(now_ns - last_step_ns_) * 1e-9);
      step_dynamics(dt);
    }
    last_step_ns_ = now_ns;

    out_state.dof = profile_.dof;
    out_state.stamp_ns = now_ns;
    out_state.status = status_;
    out_state.q = q_;
    out_state.dq = dq_;
    out_state.tau = {};
    out_state.has_ee_pose = false;
    return true;
  }

  bool write_command(const hal::JointCommand & cmd, uint64_t /*now_ns*/) noexcept override
  {
    if (!connected_) {
      return false;
    }
    mode_ = cmd.mode;
    if (cmd.mode == hal::ControlMode::HOLD) {
      q_target_ = q_;
      dq_target_.fill(0.0);
      status_ = hal::RobotStatus::IDLE;
      return true;
    }
    if (cmd.mode == hal::ControlMode::JOINT_POSITION) {
      status_ = hal::RobotStatus::ACTIVE;
      for (std::size_t i = 0U; i < profile_.dof; ++i) {
        if (std::isfinite(cmd.q_target[i])) {
          q_target_[i] = std::clamp(
            cmd.q_target[i], profile_.limits.q_min[i], profile_.limits.q_max[i]);
        }
      }
      return true;
    }
    if (cmd.mode == hal::ControlMode::JOINT_VELOCITY) {
      status_ = hal::RobotStatus::ACTIVE;
      for (std::size_t i = 0U; i < profile_.dof; ++i) {
        if (std::isfinite(cmd.dq_target[i])) {
          dq_target_[i] = std::clamp(
            cmd.dq_target[i], -profile_.limits.dq_max[i], profile_.limits.dq_max[i]);
        }
      }
      return true;
    }
    return false;
  }

private:
  void step_dynamics(double dt) noexcept
  {
    if (mode_ == hal::ControlMode::HOLD) {
      dq_.fill(0.0);
      return;
    }
    constexpr double kPosGain = 20.0;
    for (std::size_t i = 0U; i < profile_.dof; ++i) {
      if (mode_ == hal::ControlMode::JOINT_POSITION) {
        const double err = q_target_[i] - q_[i];
        const double v = std::clamp(
          kPosGain * err, -profile_.limits.dq_max[i], profile_.limits.dq_max[i]);
        const double next_q = q_[i] + v * dt;
        if ((err > 0.0 && next_q > q_target_[i]) || (err < 0.0 && next_q < q_target_[i])) {
          q_[i] = q_target_[i];
          dq_[i] = 0.0;
        } else {
          q_[i] = std::clamp(next_q, profile_.limits.q_min[i], profile_.limits.q_max[i]);
          dq_[i] = v;
        }
      } else if (mode_ == hal::ControlMode::JOINT_VELOCITY) {
        dq_[i] = dq_target_[i];
        q_[i] = std::clamp(
          q_[i] + dq_[i] * dt, profile_.limits.q_min[i], profile_.limits.q_max[i]);
      }
    }
  }

  hal::RobotProfile profile_{};
  bool connected_{false};
  hal::RobotStatus status_{hal::RobotStatus::DISCONNECTED};
  hal::ControlMode mode_{hal::ControlMode::HOLD};
  uint64_t last_step_ns_{0U};

  std::array<double, hal::kMaxJoints> q_{};
  std::array<double, hal::kMaxJoints> dq_{};
  std::array<double, hal::kMaxJoints> q_target_{};
  std::array<double, hal::kMaxJoints> dq_target_{};
};

/// Register the "mock" driver into hal::DriverRegistry.
void register_mock_driver();

}  // namespace teleop::drivers
