#pragma once

#include <Eigen/Dense>
#include <Eigen/Geometry>

#include <algorithm>
#include <array>

#include "hal/arm_interface.hpp"
#include "playground_sdk_protocol.hpp"

namespace teleop::control
{

using JointVec = Eigen::Matrix<double, 6, 1>;
using TwistVec = Eigen::Matrix<double, 6, 1>;  // [vx, vy, vz, wx, wy, wz]
using JacobianMat = Eigen::Matrix<double, 6, 6>;

struct JointLinkSpec
{
  Eigen::Vector3d offset{Eigen::Vector3d::Zero()};
  Eigen::Vector3d axis{Eigen::Vector3d::UnitZ()};
};

/// Pure Eigen3 analytical forward kinematics and geometric Jacobian for 6-DoF serial arms.
/// Default chain matches ros2-play-ground `six_dof_arm.urdf.xacro` identically.
class ArmKinematics
{
public:
  ArmKinematics(
    const std::array<JointLinkSpec, 6> & chain,
    const Eigen::Vector3d & ee_offset,
    const hal::JointLimits & limits) noexcept
  : chain_(chain), ee_offset_(ee_offset), limits_(limits)
  {
  }

  [[nodiscard]] static ArmKinematics playground_six_dof() noexcept
  {
    const std::array<JointLinkSpec, 6> chain{{
      {Eigen::Vector3d(0.0, 0.0, 0.12), Eigen::Vector3d(0.0, 0.0, 1.0)},
      {Eigen::Vector3d(0.0, 0.0, 0.10), Eigen::Vector3d(0.0, 1.0, 0.0)},
      {Eigen::Vector3d(0.0, 0.0, 0.35), Eigen::Vector3d(0.0, 1.0, 0.0)},
      {Eigen::Vector3d(0.20, 0.0, 0.0), Eigen::Vector3d(1.0, 0.0, 0.0)},
      {Eigen::Vector3d(0.15, 0.0, 0.0), Eigen::Vector3d(0.0, 1.0, 0.0)},
      {Eigen::Vector3d(0.10, 0.0, 0.0), Eigen::Vector3d(1.0, 0.0, 0.0)},
    }};
    hal::JointLimits lim{};
    lim.dof = playground_sdk::kNumJoints;
    for (std::size_t i = 0U; i < playground_sdk::kNumJoints; ++i) {
      lim.q_min[i] = playground_sdk::kJointLowerLimits[i];
      lim.q_max[i] = playground_sdk::kJointUpperLimits[i];
      lim.dq_max[i] = playground_sdk::kJointVelLimits[i];
      lim.ddq_max[i] = 10.0;
      lim.dddq_max[i] = 40.0;
    }
    return ArmKinematics(chain, Eigen::Vector3d(0.08, 0.0, 0.0), lim);
  }

  [[nodiscard]] Eigen::Isometry3d forward_kinematics(const JointVec & q) const noexcept
  {
    Eigen::Isometry3d tf = Eigen::Isometry3d::Identity();
    for (std::size_t i = 0U; i < 6U; ++i) {
      tf.translate(chain_[i].offset);
      tf.rotate(Eigen::AngleAxisd(q(static_cast<Eigen::Index>(i)), chain_[i].axis));
    }
    tf.translate(ee_offset_);
    return tf;
  }

  [[nodiscard]] JacobianMat geometric_jacobian(const JointVec & q) const noexcept
  {
    std::array<Eigen::Vector3d, 6> origins{};
    std::array<Eigen::Vector3d, 6> axes_world{};

    Eigen::Isometry3d tf = Eigen::Isometry3d::Identity();
    for (std::size_t i = 0U; i < 6U; ++i) {
      tf.translate(chain_[i].offset);
      origins[i] = tf.translation();
      axes_world[i] = tf.linear() * chain_[i].axis;
      tf.rotate(Eigen::AngleAxisd(q(static_cast<Eigen::Index>(i)), chain_[i].axis));
    }
    tf.translate(ee_offset_);
    const Eigen::Vector3d p_ee = tf.translation();

    JacobianMat J = JacobianMat::Zero();
    for (std::size_t i = 0U; i < 6U; ++i) {
      const auto col = static_cast<Eigen::Index>(i);
      J.block<3, 1>(0, col) = axes_world[i].cross(p_ee - origins[i]);
      J.block<3, 1>(3, col) = axes_world[i];
    }
    return J;
  }

  [[nodiscard]] JointVec clamp_joints(const JointVec & q) const noexcept
  {
    JointVec out = q;
    for (std::size_t i = 0U; i < 6U; ++i) {
      const auto idx = static_cast<Eigen::Index>(i);
      out(idx) = std::clamp(out(idx), limits_.q_min[i], limits_.q_max[i]);
    }
    return out;
  }

  [[nodiscard]] const hal::JointLimits & limits() const noexcept { return limits_; }

  [[nodiscard]] static JointVec ready_pose() noexcept
  {
    JointVec q;
    q << 0.0, 0.25, -0.35, 0.0, 0.55, 0.0;
    return q;
  }

  [[nodiscard]] static JointVec singular_pose() noexcept
  {
    JointVec q;
    q << 0.0, 0.0, -1.55, 0.0, 0.01, 0.0;
    return q;
  }

private:
  std::array<JointLinkSpec, 6> chain_{};
  Eigen::Vector3d ee_offset_{Eigen::Vector3d::Zero()};
  hal::JointLimits limits_{};
};

}  // namespace teleop::control
