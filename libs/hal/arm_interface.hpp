#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>

#include "hal/robot_profile.hpp"

namespace teleop::hal
{

enum class RobotStatus : uint8_t
{
  DISCONNECTED = 0,
  IDLE = 1,
  ACTIVE = 2,
  LIMIT_VIOLATION = 3,
  FAULT = 4,
  INITIALIZING = 5,
};

enum class ControlMode : uint8_t
{
  HOLD = 0,
  JOINT_POSITION = 1,
  JOINT_VELOCITY = 2,
  JOINT_TORQUE = 3,
  CARTESIAN_POSE = 4,
  CARTESIAN_TWIST = 5,
};

struct JointState
{
  std::size_t dof{6U};
  uint64_t stamp_ns{0U};
  RobotStatus status{RobotStatus::DISCONNECTED};
  std::array<double, kMaxJoints> q{};
  std::array<double, kMaxJoints> dq{};
  std::array<double, kMaxJoints> tau{};
  bool has_ee_pose{false};
  std::array<double, 3> ee_pos{};
  std::array<double, 4> ee_quat{1.0, 0.0, 0.0, 0.0};  // [w, x, y, z]
};

struct JointCommand
{
  std::size_t dof{6U};
  ControlMode mode{ControlMode::HOLD};
  std::array<double, kMaxJoints> q_target{};
  std::array<double, kMaxJoints> dq_target{};
  std::array<double, kMaxJoints> tau_target{};
  std::array<double, 3> cartesian_pos{};
  std::array<double, 4> cartesian_quat{1.0, 0.0, 0.0, 0.0};  // [w, x, y, z]
  std::array<double, 6> cartesian_twist{};                   // [vx, vy, vz, wx, wy, wz]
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

/// Abstract interface for parallel-jaw or dexterous grippers.
class GripperInterface
{
public:
  virtual ~GripperInterface() = default;

  virtual bool connect() { return true; }
  virtual void disconnect() {}
  [[nodiscard]] virtual bool is_connected() const noexcept { return true; }

  virtual bool read_state(GripperState & out_state) noexcept = 0;
  virtual bool write_command(const GripperCommand & cmd, double dt_sec) noexcept = 0;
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

  /// Full hardware profile (kinematics, ready pose, workspace, capabilities).
  /// Drivers should override this to inject their exact geometry and safety bounds.
  [[nodiscard]] virtual const RobotProfile & profile() const noexcept
  {
    static const RobotProfile kFallback = make_generic_six_dof_profile();
    return kFallback;
  }

  [[nodiscard]] virtual const ArmCapabilities & capabilities() const noexcept
  {
    return profile().capabilities;
  }

  /// Optional hardware fault / protective-stop recovery hook (non-RT or fast state clear).
  virtual bool clear_fault() noexcept { return true; }

  /// Optional vendor-bundled gripper (e.g. Franka Hand, Kinova, Robotiq tool bus).
  /// Return nullptr to use the daemon's default simulated/standalone gripper.
  [[nodiscard]] virtual GripperInterface * paired_gripper() noexcept { return nullptr; }

  virtual bool read_state(JointState & out_state, uint64_t now_ns) noexcept = 0;
  virtual bool write_command(const JointCommand & cmd, uint64_t now_ns) noexcept = 0;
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
