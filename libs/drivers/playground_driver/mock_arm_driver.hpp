#pragma once

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>

#include "hal/arm_interface.hpp"
#include "playground_sdk_protocol.hpp"

namespace teleop::drivers
{

/// In-process RT-safe 6-DoF simulated arm driver implementing hal::ArmInterface.
/// Enables standalone daemon execution and benchmarking without ROS 2.
class MockArmDriver final : public hal::ArmInterface
{
public:
  MockArmDriver()
  {
    limits_.dof = playground_sdk::kNumJoints;
    for (std::size_t i = 0U; i < playground_sdk::kNumJoints; ++i) {
      limits_.q_min[i] = playground_sdk::kJointLowerLimits[i];
      limits_.q_max[i] = playground_sdk::kJointUpperLimits[i];
      limits_.dq_max[i] = playground_sdk::kJointVelLimits[i];
      limits_.ddq_max[i] = 10.0;
      limits_.dddq_max[i] = 40.0;
      q_[i] = playground_sdk::kInitialJointPositions[i];
      q_target_[i] = playground_sdk::kInitialJointPositions[i];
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
  [[nodiscard]] std::size_t dof() const noexcept override { return playground_sdk::kNumJoints; }
  [[nodiscard]] const hal::JointLimits & limits() const noexcept override { return limits_; }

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

    out_state.dof = playground_sdk::kNumJoints;
    out_state.stamp_ns = now_ns;
    out_state.status = status_;
    out_state.q = q_;
    out_state.dq = dq_;
    out_state.tau = {};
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
    status_ = hal::RobotStatus::ACTIVE;
    for (std::size_t i = 0U; i < playground_sdk::kNumJoints; ++i) {
      if (cmd.mode == hal::ControlMode::JOINT_POSITION && std::isfinite(cmd.q_target[i])) {
        q_target_[i] = std::clamp(cmd.q_target[i], limits_.q_min[i], limits_.q_max[i]);
      } else if (cmd.mode == hal::ControlMode::JOINT_VELOCITY && std::isfinite(cmd.dq_target[i])) {
        dq_target_[i] = std::clamp(cmd.dq_target[i], -limits_.dq_max[i], limits_.dq_max[i]);
      }
    }
    return true;
  }

private:
  void step_dynamics(double dt) noexcept
  {
    if (mode_ == hal::ControlMode::HOLD) {
      dq_.fill(0.0);
      return;
    }
    constexpr double kPosGain = 20.0;
    for (std::size_t i = 0U; i < playground_sdk::kNumJoints; ++i) {
      if (mode_ == hal::ControlMode::JOINT_POSITION) {
        const double err = q_target_[i] - q_[i];
        const double v = std::clamp(kPosGain * err, -limits_.dq_max[i], limits_.dq_max[i]);
        const double next_q = q_[i] + v * dt;
        if ((err > 0.0 && next_q > q_target_[i]) || (err < 0.0 && next_q < q_target_[i])) {
          q_[i] = q_target_[i];
          dq_[i] = 0.0;
        } else {
          q_[i] = std::clamp(next_q, limits_.q_min[i], limits_.q_max[i]);
          dq_[i] = v;
        }
      } else if (mode_ == hal::ControlMode::JOINT_VELOCITY) {
        dq_[i] = dq_target_[i];
        q_[i] = std::clamp(q_[i] + dq_[i] * dt, limits_.q_min[i], limits_.q_max[i]);
      }
    }
  }

  hal::JointLimits limits_{};
  bool connected_{false};
  hal::RobotStatus status_{hal::RobotStatus::DISCONNECTED};
  hal::ControlMode mode_{hal::ControlMode::HOLD};
  uint64_t last_step_ns_{0U};

  std::array<double, hal::kMaxJoints> q_{};
  std::array<double, hal::kMaxJoints> dq_{};
  std::array<double, hal::kMaxJoints> q_target_{};
  std::array<double, hal::kMaxJoints> dq_target_{};
};

}  // namespace teleop::drivers
