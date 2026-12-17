#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>

namespace teleop::hal
{

inline constexpr std::size_t kMaxJoints = 7U;

enum class RobotStatus : uint8_t
{
  DISCONNECTED = 0,
  IDLE = 1,
  ACTIVE = 2,
  LIMIT_VIOLATION = 3,
  FAULT = 4,
};

enum class ControlMode : uint8_t
{
  HOLD = 0,
  JOINT_POSITION = 1,
  JOINT_VELOCITY = 2,
};

struct JointState
{
  std::size_t dof{6U};
  uint64_t stamp_ns{0U};
  RobotStatus status{RobotStatus::DISCONNECTED};
  std::array<double, kMaxJoints> q{};
  std::array<double, kMaxJoints> dq{};
  std::array<double, kMaxJoints> tau{};
};

struct JointCommand
{
  std::size_t dof{6U};
  ControlMode mode{ControlMode::HOLD};
  std::array<double, kMaxJoints> q_target{};
  std::array<double, kMaxJoints> dq_target{};
};

struct JointLimits
{
  std::size_t dof{6U};
  std::array<double, kMaxJoints> q_min{};
  std::array<double, kMaxJoints> q_max{};
  std::array<double, kMaxJoints> dq_max{};
  std::array<double, kMaxJoints> ddq_max{};
  std::array<double, kMaxJoints> dddq_max{};
};

struct GripperState
{
  float position{0.0F};  // [0.0 = open, 1.0 = closed]
  bool is_moving{false};
};

struct GripperCommand
{
  float target_position{0.0F};  // [0.0 = open, 1.0 = closed]
  float max_effort{0.5F};
};

/// Hardware-agnostic abstract interface for commercial robot arms.
/// Implementations must be RT-safe (zero heap allocations, zero blocking locks) in
/// read_state() and write_command().
class ArmInterface
{
public:
  virtual ~ArmInterface() = default;

  virtual bool connect() = 0;
  virtual void disconnect() = 0;
  [[nodiscard]] virtual bool is_connected() const noexcept = 0;

  [[nodiscard]] virtual std::size_t dof() const noexcept = 0;
  [[nodiscard]] virtual const JointLimits & limits() const noexcept = 0;

  virtual bool read_state(JointState & out_state, uint64_t now_ns) noexcept = 0;
  virtual bool write_command(const JointCommand & cmd, uint64_t now_ns) noexcept = 0;
};

/// Abstract interface for parallel-jaw or dexterous grippers.
class GripperInterface
{
public:
  virtual ~GripperInterface() = default;

  virtual bool read_state(GripperState & out_state) noexcept = 0;
  virtual bool write_command(const GripperCommand & cmd, double dt_sec) noexcept = 0;
};

/// Deterministic first-order simulated gripper for hardware setups without a physical gripper.
class SimulatedGripper final : public GripperInterface
{
public:
  bool read_state(GripperState & out_state) noexcept override
  {
    out_state = state_;
    return true;
  }

  bool write_command(const GripperCommand & cmd, double dt_sec) noexcept override
  {
    const float target = std::clamp(cmd.target_position, 0.0F, 1.0F);
    const float err = target - state_.position;
    if (std::abs(err) < 1e-3F || dt_sec <= 0.0) {
      state_.position = target;
      state_.is_moving = false;
      return true;
    }
    constexpr float kMaxSpeed = 2.0F;  // full stroke in 0.5 s
    const float step = std::clamp(err, -kMaxSpeed * static_cast<float>(dt_sec),
      kMaxSpeed * static_cast<float>(dt_sec));
    state_.position = std::clamp(state_.position + step, 0.0F, 1.0F);
    state_.is_moving = std::abs(target - state_.position) >= 1e-3F;
    return true;
  }

private:
  GripperState state_{};
};

}  // namespace teleop::hal
