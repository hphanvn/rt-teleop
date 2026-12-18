#pragma once

#include <Eigen/Dense>
#include <Eigen/Geometry>

#include <algorithm>
#include <array>
#include <cstddef>

#include "hal/robot_profile.hpp"

namespace teleop::control
{

using JointVec = Eigen::Matrix<double, hal::kMaxJoints, 1>;
using TwistVec = Eigen::Matrix<double, 6, 1>;  // [vx, vy, vz, wx, wy, wz]
using JacobianMat = Eigen::Matrix<double, 6, hal::kMaxJoints>;

struct JointLinkSpec
{
  Eigen::Vector3d offset{Eigen::Vector3d::Zero()};
  Eigen::Matrix3d origin_rot{Eigen::Matrix3d::Identity()};
  Eigen::Vector3d axis{Eigen::Vector3d::UnitZ()};
  bool is_prismatic{false};
};

[[nodiscard]] inline Eigen::Matrix3d rpy_to_matrix(const std::array<double, 3> & rpy) noexcept
{
  return (Eigen::AngleAxisd(rpy[2], Eigen::Vector3d::UnitZ()) *
          Eigen::AngleAxisd(rpy[1], Eigen::Vector3d::UnitY()) *
          Eigen::AngleAxisd(rpy[0], Eigen::Vector3d::UnitX()))
    .toRotationMatrix();
}

/// Pure Eigen3 analytical forward kinematics and geometric Jacobian for N-DoF serial arms
/// (1 <= dof <= hal::kMaxJoints). Zero heap allocations; constructed from hal::RobotProfile.
class ArmKinematics
{
public:
  ArmKinematics() noexcept
  : ArmKinematics(hal::make_generic_six_dof_profile())
  {
  }

  explicit ArmKinematics(const hal::RobotProfile & profile) noexcept
  : dof_(std::clamp<std::size_t>(profile.dof, 1U, hal::kMaxJoints)),
    limits_(profile.limits)
  {
    limits_.dof = dof_;
    base_mount_tf_ = Eigen::Isometry3d::Identity();
    base_mount_tf_.translate(Eigen::Vector3d(
      profile.base_mount.xyz[0], profile.base_mount.xyz[1], profile.base_mount.xyz[2]));
    base_mount_tf_.linear() = rpy_to_matrix(profile.base_mount.rpy);

    ee_tf_ = Eigen::Isometry3d::Identity();
    ee_tf_.translate(Eigen::Vector3d(
      profile.ee_offset.xyz[0], profile.ee_offset.xyz[1], profile.ee_offset.xyz[2]));
    ee_tf_.linear() = rpy_to_matrix(profile.ee_offset.rpy);

    ready_pose_.setZero();
    for (std::size_t i = 0U; i < dof_; ++i) {
      chain_[i].offset = Eigen::Vector3d(
        profile.chain[i].xyz[0], profile.chain[i].xyz[1], profile.chain[i].xyz[2]);
      chain_[i].origin_rot = rpy_to_matrix(profile.chain[i].rpy);
      const Eigen::Vector3d ax(
        profile.chain[i].axis[0], profile.chain[i].axis[1], profile.chain[i].axis[2]);
      chain_[i].axis = (ax.norm() > 1e-9) ? ax.normalized() : Eigen::Vector3d::UnitZ();
      chain_[i].is_prismatic = profile.chain[i].is_prismatic;
      ready_pose_(static_cast<Eigen::Index>(i)) = profile.ready_pose[i];
    }
  }

  [[nodiscard]] static ArmKinematics from_profile(const hal::RobotProfile & profile) noexcept
  {
    return ArmKinematics(profile);
  }

  [[nodiscard]] static ArmKinematics generic_six_dof() noexcept
  {
    return ArmKinematics(hal::make_generic_six_dof_profile());
  }

  [[nodiscard]] static ArmKinematics generic_seven_dof() noexcept
  {
    return ArmKinematics(hal::make_generic_seven_dof_profile());
  }

  [[nodiscard]] std::size_t dof() const noexcept { return dof_; }

  [[nodiscard]] Eigen::Isometry3d forward_kinematics(const JointVec & q) const noexcept
  {
    Eigen::Isometry3d tf = base_mount_tf_;
    for (std::size_t i = 0U; i < dof_; ++i) {
      tf.translate(chain_[i].offset);
      tf.linear() = tf.linear() * chain_[i].origin_rot;
      const double qi = q(static_cast<Eigen::Index>(i));
      if (chain_[i].is_prismatic) {
        tf.translate(chain_[i].axis * qi);
      } else {
        tf.rotate(Eigen::AngleAxisd(qi, chain_[i].axis));
      }
    }
    tf = tf * ee_tf_;
    return tf;
  }

  [[nodiscard]] JacobianMat geometric_jacobian(const JointVec & q) const noexcept
  {
    std::array<Eigen::Vector3d, hal::kMaxJoints> origins{};
    std::array<Eigen::Vector3d, hal::kMaxJoints> axes_world{};

    Eigen::Isometry3d tf = base_mount_tf_;
    for (std::size_t i = 0U; i < dof_; ++i) {
      tf.translate(chain_[i].offset);
      tf.linear() = tf.linear() * chain_[i].origin_rot;
      origins[i] = tf.translation();
      axes_world[i] = tf.linear() * chain_[i].axis;
      const double qi = q(static_cast<Eigen::Index>(i));
      if (chain_[i].is_prismatic) {
        tf.translate(chain_[i].axis * qi);
      } else {
        tf.rotate(Eigen::AngleAxisd(qi, chain_[i].axis));
      }
    }
    tf = tf * ee_tf_;
    const Eigen::Vector3d p_ee = tf.translation();

    JacobianMat J = JacobianMat::Zero();
    for (std::size_t i = 0U; i < dof_; ++i) {
      const auto col = static_cast<Eigen::Index>(i);
      if (chain_[i].is_prismatic) {
        J.block<3, 1>(0, col) = axes_world[i];
      } else {
        J.block<3, 1>(0, col) = axes_world[i].cross(p_ee - origins[i]);
        J.block<3, 1>(3, col) = axes_world[i];
      }
    }
    return J;
  }

  [[nodiscard]] JointVec clamp_joints(const JointVec & q) const noexcept
  {
    JointVec out = JointVec::Zero();
    for (std::size_t i = 0U; i < dof_; ++i) {
      const auto idx = static_cast<Eigen::Index>(i);
      out(idx) = std::clamp(q(idx), limits_.q_min[i], limits_.q_max[i]);
    }
    return out;
  }

  [[nodiscard]] const hal::JointLimits & limits() const noexcept { return limits_; }
  [[nodiscard]] const JointVec & ready_pose() const noexcept { return ready_pose_; }

  [[nodiscard]] static JointVec generic_six_dof_singular_pose() noexcept
  {
    JointVec q = JointVec::Zero();
    q(0) = 0.0;
    q(1) = 0.0;
    q(2) = -1.55;
    q(3) = 0.0;
    q(4) = 0.01;
    q(5) = 0.0;
    return q;
  }

private:
  std::size_t dof_{6U};
  std::array<JointLinkSpec, hal::kMaxJoints> chain_{};
  Eigen::Isometry3d base_mount_tf_{Eigen::Isometry3d::Identity()};
  Eigen::Isometry3d ee_tf_{Eigen::Isometry3d::Identity()};
  hal::JointLimits limits_{};
  JointVec ready_pose_{JointVec::Zero()};
};

}  // namespace teleop::control
