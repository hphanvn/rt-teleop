#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <string>

namespace teleop::hal
{

inline constexpr std::size_t kMaxJoints = 7U;

struct JointLimits
{
  std::size_t dof{6U};
  std::array<double, kMaxJoints> q_min{};
  std::array<double, kMaxJoints> q_max{};
  std::array<double, kMaxJoints> dq_max{};
  std::array<double, kMaxJoints> ddq_max{};
  std::array<double, kMaxJoints> dddq_max{};
};

/// Kinematic specification for a single joint in a serial chain (URDF origin + axis).
struct LinkOriginSpec
{
  std::array<double, 3> xyz{0.0, 0.0, 0.0};
  std::array<double, 3> rpy{0.0, 0.0, 0.0};
  std::array<double, 3> axis{0.0, 0.0, 1.0};
  bool is_prismatic{false};
};

/// Rigid 3D transform specification (translation [m] + intrinsic XYZ / extrinsic ZYX RPY [rad]).
struct TransformSpec
{
  std::array<double, 3> xyz{0.0, 0.0, 0.0};
  std::array<double, 3> rpy{0.0, 0.0, 0.0};
};

/// Hardware-independent Cartesian safety limits in robot base frame.
struct WorkspaceBoundsSpec
{
  std::array<double, 3> min_bound{-0.85, -0.85, 0.02};
  std::array<double, 3> max_bound{0.85, 0.85, 1.00};
  double virtual_table_z{0.02};
  double max_reach_radius{0.95};
  std::array<double, 3> shoulder_origin{0.0, 0.0, 0.25};
  double max_linear_speed{0.50};   // m/s
  double max_angular_speed{1.50};  // rad/s
};

/// Declares which control interfaces and runtime behaviors a robot vendor driver supports.
struct ArmCapabilities
{
  bool supports_joint_position{true};
  bool supports_joint_velocity{false};
  bool supports_joint_torque{false};
  bool supports_cartesian_pose{false};
  bool supports_cartesian_twist{false};
  bool has_fault_recovery{false};
  bool is_callback_driven{false};
  int preferred_rate_hz{500};
};

/// Complete robot hardware description injected by a driver or loaded from a robot config file.
struct RobotProfile
{
  std::string name{"generic_6dof"};
  std::size_t dof{6U};
  std::array<LinkOriginSpec, kMaxJoints> chain{};
  TransformSpec ee_offset{};
  TransformSpec base_mount{};
  JointLimits limits{};
  std::array<double, kMaxJoints> ready_pose{};
  WorkspaceBoundsSpec workspace{};
  ArmCapabilities capabilities{};
};

/// Generic 6-DoF serial arm profile (vendor-neutral default for standalone mock/testing).
[[nodiscard]] inline RobotProfile make_generic_six_dof_profile()
{
  RobotProfile p{};
  p.name = "generic_6dof";
  p.dof = 6U;
  p.chain[0] = {{0.00, 0.00, 0.12}, {0.0, 0.0, 0.0}, {0.0, 0.0, 1.0}, false};
  p.chain[1] = {{0.00, 0.00, 0.10}, {0.0, 0.0, 0.0}, {0.0, 1.0, 0.0}, false};
  p.chain[2] = {{0.00, 0.00, 0.35}, {0.0, 0.0, 0.0}, {0.0, 1.0, 0.0}, false};
  p.chain[3] = {{0.20, 0.00, 0.00}, {0.0, 0.0, 0.0}, {1.0, 0.0, 0.0}, false};
  p.chain[4] = {{0.15, 0.00, 0.00}, {0.0, 0.0, 0.0}, {0.0, 1.0, 0.0}, false};
  p.chain[5] = {{0.10, 0.00, 0.00}, {0.0, 0.0, 0.0}, {1.0, 0.0, 0.0}, false};
  p.ee_offset = {{0.08, 0.00, 0.00}, {0.0, 0.0, 0.0}};

  p.limits.dof = 6U;
  p.limits.q_min = {-2.80, -1.57, -2.20, -2.80, -2.00, -3.14, 0.0};
  p.limits.q_max = {2.80, 1.57, 2.20, 2.80, 2.00, 3.14, 0.0};
  p.limits.dq_max = {2.0, 2.0, 2.5, 3.0, 3.0, 3.5, 0.0};
  p.limits.ddq_max = {10.0, 10.0, 10.0, 10.0, 10.0, 10.0, 0.0};
  p.limits.dddq_max = {40.0, 40.0, 40.0, 40.0, 40.0, 40.0, 0.0};

  p.ready_pose = {0.0, 0.25, -0.35, 0.0, 0.55, 0.0, 0.0};

  p.workspace.min_bound = {0.15, -0.45, 0.05};
  p.workspace.max_bound = {0.75, 0.45, 0.85};
  p.workspace.virtual_table_z = 0.05;
  p.workspace.max_reach_radius = 0.92;
  p.workspace.shoulder_origin = {0.0, 0.0, 0.22};
  p.workspace.max_linear_speed = 0.50;
  p.workspace.max_angular_speed = 1.50;

  p.capabilities.supports_joint_position = true;
  p.capabilities.supports_joint_velocity = true;
  p.capabilities.preferred_rate_hz = 500;
  return p;
}

/// Generic 7-DoF redundant anthropomorphic arm profile (e.g. Franka/iiwa/Gen3-class kinematics).
[[nodiscard]] inline RobotProfile make_generic_seven_dof_profile()
{
  RobotProfile p{};
  p.name = "generic_7dof";
  p.dof = 7U;
  p.chain[0] = {{0.00, 0.00, 0.16}, {0.0, 0.0, 0.0}, {0.0, 0.0, 1.0}, false};
  p.chain[1] = {{0.00, 0.00, 0.17}, {0.0, 0.0, 0.0}, {0.0, 1.0, 0.0}, false};
  p.chain[2] = {{0.00, 0.00, 0.20}, {0.0, 0.0, 0.0}, {0.0, 0.0, 1.0}, false};
  p.chain[3] = {{0.08, 0.00, 0.16}, {0.0, 0.0, 0.0}, {0.0, 1.0, 0.0}, false};
  p.chain[4] = {{0.16, 0.00, 0.00}, {0.0, 0.0, 0.0}, {1.0, 0.0, 0.0}, false};
  p.chain[5] = {{0.16, 0.00, 0.00}, {0.0, 0.0, 0.0}, {0.0, 1.0, 0.0}, false};
  p.chain[6] = {{0.08, 0.00, 0.00}, {0.0, 0.0, 0.0}, {1.0, 0.0, 0.0}, false};
  p.ee_offset = {{0.08, 0.00, 0.00}, {0.0, 0.0, 0.0}};

  p.limits.dof = 7U;
  p.limits.q_min = {-2.89, -1.76, -2.89, -2.50, -2.89, -2.20, -2.89};
  p.limits.q_max = {2.89, 1.76, 2.89, 2.50, 2.89, 2.20, 2.89};
  p.limits.dq_max = {2.17, 2.17, 2.17, 2.17, 2.61, 2.61, 2.61};
  p.limits.ddq_max = {10.0, 10.0, 10.0, 10.0, 12.0, 12.0, 12.0};
  p.limits.dddq_max = {40.0, 40.0, 40.0, 40.0, 50.0, 50.0, 50.0};

  p.ready_pose = {0.0, 0.25, 0.0, 0.35, 0.0, 0.45, 0.0};

  p.workspace.min_bound = {0.12, -0.55, 0.05};
  p.workspace.max_bound = {0.82, 0.55, 0.95};
  p.workspace.virtual_table_z = 0.05;
  p.workspace.max_reach_radius = 0.95;
  p.workspace.shoulder_origin = {0.0, 0.0, 0.33};
  p.workspace.max_linear_speed = 0.50;
  p.workspace.max_angular_speed = 1.50;

  p.capabilities.supports_joint_position = true;
  p.capabilities.supports_joint_velocity = true;
  p.capabilities.preferred_rate_hz = 1000;
  return p;
}

}  // namespace teleop::hal
