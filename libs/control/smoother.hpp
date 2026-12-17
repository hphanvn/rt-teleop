#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>

#include "hal/arm_interface.hpp"

#ifdef TELEOP_HAS_RUCKIG
#include <ruckig/ruckig.hpp>
#endif

namespace teleop::control
{

struct SmootherOutput
{
  std::array<double, 6> q{};
  std::array<double, 6> dq{};
  std::array<double, 6> ddq{};
  bool finished{false};
};

/// Zero-allocation jerk-limited critically-damped trajectory tracker (fallback & unit-tested).
template<std::size_t DoF = 6U>
class CriticallyDampedSmoother
{
public:
  explicit CriticallyDampedSmoother(double dt_sec = 0.001) noexcept
  : dt_sec_(std::max(dt_sec, 1e-4))
  {
  }

  void set_limits(const hal::JointLimits & limits) noexcept { limits_ = limits; }

  void reset(const std::array<double, DoF> & q0) noexcept
  {
    q_ = q0;
    dq_.fill(0.0);
    ddq_.fill(0.0);
  }

  void sync_state(
    const std::array<double, DoF> & q,
    const std::array<double, DoF> & dq,
    const std::array<double, DoF> & ddq) noexcept
  {
    q_ = q;
    dq_ = dq;
    ddq_ = ddq;
  }

  [[nodiscard]] SmootherOutput step_position(const std::array<double, DoF> & q_target) noexcept
  {
    SmootherOutput out{};
    const double dt = dt_sec_;
    bool all_done = true;

    for (std::size_t i = 0U; i < DoF; ++i) {
      const double target = std::clamp(q_target[i], limits_.q_min[i], limits_.q_max[i]);
      const double err = target - q_[i];
      const double a_max = std::max(0.1, limits_.ddq_max[i]);
      const double v_max = std::max(0.05, limits_.dq_max[i]);
      const double j_max = std::max(1.0, limits_.dddq_max[i]);

      // 3rd-order critically-damped tracker (triple pole at -omega = -10 rad/s)
      // clamped to hardware jerk, acceleration, and velocity limits.
      constexpr double kOmega = 10.0;
      constexpr double kKp = kOmega * kOmega * kOmega;
      constexpr double kKv = 3.0 * kOmega * kOmega;
      constexpr double kKa = 3.0 * kOmega;

      const double j_raw = kKp * err - kKv * dq_[i] - kKa * ddq_[i];
      const double j = std::clamp(j_raw, -j_max, j_max);

      ddq_[i] = std::clamp(ddq_[i] + j * dt, -a_max, a_max);
      dq_[i] = std::clamp(dq_[i] + ddq_[i] * dt, -v_max, v_max);
      q_[i] = std::clamp(q_[i] + dq_[i] * dt, limits_.q_min[i], limits_.q_max[i]);

      if (std::abs(target - q_[i]) > 1e-4 || std::abs(dq_[i]) > 1e-3) {
        all_done = false;
      }
    }

    for (std::size_t i = 0U; i < DoF; ++i) {
      out.q[i] = q_[i];
      out.dq[i] = dq_[i];
      out.ddq[i] = ddq_[i];
    }
    out.finished = all_done;
    return out;
  }

  /// Jerk-limited smooth deceleration to zero joint velocity (for FAULT_STOP).
  [[nodiscard]] SmootherOutput step_stop() noexcept
  {
    SmootherOutput out{};
    const double dt = dt_sec_;
    bool stopped = true;

    for (std::size_t i = 0U; i < DoF; ++i) {
      const double a_max = std::max(0.1, limits_.ddq_max[i]);
      const double j_max = std::max(1.0, limits_.dddq_max[i]);
      const double a_des = std::clamp(-dq_[i] / dt, -a_max, a_max);
      const double j = std::clamp((a_des - ddq_[i]) / dt, -j_max, j_max);

      ddq_[i] = std::clamp(ddq_[i] + j * dt, -a_max, a_max);
      double next_v = dq_[i] + ddq_[i] * dt;
      if ((dq_[i] > 0.0 && next_v < 0.0) || (dq_[i] < 0.0 && next_v > 0.0) ||
        std::abs(next_v) < 1e-4)
      {
        next_v = 0.0;
        ddq_[i] = 0.0;
      } else {
        stopped = false;
      }
      dq_[i] = next_v;
      q_[i] = std::clamp(q_[i] + dq_[i] * dt, limits_.q_min[i], limits_.q_max[i]);

      out.q[i] = q_[i];
      out.dq[i] = dq_[i];
      out.ddq[i] = ddq_[i];
    }
    out.finished = stopped;
    return out;
  }

private:
  double dt_sec_{0.001};
  hal::JointLimits limits_{};
  std::array<double, DoF> q_{};
  std::array<double, DoF> dq_{};
  std::array<double, DoF> ddq_{};
};

/// Online jerk-limited trajectory generator (Ruckig when available, critically-damped fallback).
/// All state is stack/member-allocated; zero heap allocations in step_position() and step_stop().
class TrajectorySmoother
{
public:
  explicit TrajectorySmoother(double dt_sec = 0.001) noexcept
  : dt_sec_(std::max(dt_sec, 1e-4)),
    fallback_(dt_sec_)
#ifdef TELEOP_HAS_RUCKIG
    , otg_(dt_sec_)
#endif
  {
  }

  void set_limits(const hal::JointLimits & limits) noexcept
  {
    limits_ = limits;
    fallback_.set_limits(limits);
#ifdef TELEOP_HAS_RUCKIG
    std::array<double, 6> q_min_arr{};
    std::array<double, 6> q_max_arr{};
    for (std::size_t i = 0U; i < 6U; ++i) {
      q_min_arr[i] = limits.q_min[i];
      q_max_arr[i] = limits.q_max[i];
      input_.max_velocity[i] = limits.dq_max[i];
      input_.max_acceleration[i] = limits.ddq_max[i];
      input_.max_jerk[i] = limits.dddq_max[i];
    }
    input_.min_position = q_min_arr;
    input_.max_position = q_max_arr;
#endif
  }

  void reset(const std::array<double, 6> & q0) noexcept
  {
    fallback_.reset(q0);
#ifdef TELEOP_HAS_RUCKIG
    input_.current_position = q0;
    input_.current_velocity.fill(0.0);
    input_.current_acceleration.fill(0.0);
    input_.target_position = q0;
    input_.target_velocity.fill(0.0);
    input_.target_acceleration.fill(0.0);
    input_.control_interface = ruckig::ControlInterface::Position;
#endif
  }

  [[nodiscard]] SmootherOutput step_position(
    const std::array<double, 6> & q_target,
    const std::array<double, 6> & dq_target = {}) noexcept
  {
#ifdef TELEOP_HAS_RUCKIG
    input_.control_interface = ruckig::ControlInterface::Position;
    for (std::size_t i = 0U; i < 6U; ++i) {
      input_.target_position[i] = std::clamp(q_target[i], limits_.q_min[i], limits_.q_max[i]);
      input_.target_velocity[i] = std::clamp(dq_target[i], -limits_.dq_max[i], limits_.dq_max[i]);
      input_.target_acceleration[i] = 0.0;
    }
    const auto res = otg_.update(input_, output_);
    if (res == ruckig::Result::Working || res == ruckig::Result::Finished) {
      output_.pass_to_input(input_);
      SmootherOutput out{};
      out.q = output_.new_position;
      out.dq = output_.new_velocity;
      out.ddq = output_.new_acceleration;
      out.finished = (res == ruckig::Result::Finished);
      return out;
    }
    fallback_.sync_state(
      input_.current_position, input_.current_velocity, input_.current_acceleration);
#else
    (void)dq_target;
#endif
    const auto fb_out = fallback_.step_position(q_target);
#ifdef TELEOP_HAS_RUCKIG
    input_.current_position = fb_out.q;
    input_.current_velocity = fb_out.dq;
    input_.current_acceleration = fb_out.ddq;
#endif
    return fb_out;
  }

  [[nodiscard]] SmootherOutput step_stop() noexcept
  {
#ifdef TELEOP_HAS_RUCKIG
    input_.control_interface = ruckig::ControlInterface::Velocity;
    input_.target_velocity.fill(0.0);
    input_.target_acceleration.fill(0.0);
    const auto res = otg_.update(input_, output_);
    if (res == ruckig::Result::Working || res == ruckig::Result::Finished) {
      output_.pass_to_input(input_);
      SmootherOutput out{};
      out.q = output_.new_position;
      out.dq = output_.new_velocity;
      out.ddq = output_.new_acceleration;
      out.finished = (res == ruckig::Result::Finished);
      return out;
    }
    fallback_.sync_state(
      input_.current_position, input_.current_velocity, input_.current_acceleration);
#endif
    const auto fb_out = fallback_.step_stop();
#ifdef TELEOP_HAS_RUCKIG
    input_.current_position = fb_out.q;
    input_.current_velocity = fb_out.dq;
    input_.current_acceleration = fb_out.ddq;
#endif
    return fb_out;
  }

  [[nodiscard]] static constexpr bool using_ruckig() noexcept
  {
#ifdef TELEOP_HAS_RUCKIG
    return true;
#else
    return false;
#endif
  }

private:
  double dt_sec_{0.001};
  hal::JointLimits limits_{};
  CriticallyDampedSmoother<6U> fallback_;
#ifdef TELEOP_HAS_RUCKIG
  ruckig::Ruckig<6> otg_;
  ruckig::InputParameter<6> input_{};
  ruckig::OutputParameter<6> output_{};
#endif
};

}  // namespace teleop::control
