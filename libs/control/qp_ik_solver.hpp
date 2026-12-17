#pragma once

#include <Eigen/Dense>
#include <Eigen/Geometry>

#include "control/kinematics.hpp"
#include "hal/arm_interface.hpp"

namespace teleop::control
{

struct QpIkConfig
{
  double lambda_min{0.01};
  double lambda_max{0.15};
  double sigma_threshold{0.08};
  double posture_weight{1e-3};
  double posture_gain{1.0};
  double pos_weight{1.0};
  double rot_weight{0.6};
  double kp_pos{8.0};
  double kp_rot{6.0};
  double max_linear_twist{0.5};
  double max_angular_twist{1.5};
  int max_qp_iters{60};
  double qp_tol{1e-9};
};

struct QpIkResult
{
  JointVec dq{JointVec::Zero()};
  JointVec q_next{JointVec::Zero()};
  double sigma_min{0.0};
  double manipulability{0.0};
  double damping_used{0.0};
  bool singularity_damped{false};
  bool limit_active{false};
  int qp_iters{0};
};

/// Real-time singularity-damped differential IK solver with hard joint position,
/// velocity, and acceleration box constraints.
/// Uses purely fixed-size stack-allocated Eigen types (zero heap allocations).
class QpIkSolver
{
public:
  explicit QpIkSolver(const QpIkConfig & cfg = QpIkConfig{}) noexcept : cfg_(cfg) {}

  void set_config(const QpIkConfig & cfg) noexcept { cfg_ = cfg; }
  [[nodiscard]] const QpIkConfig & config() const noexcept { return cfg_; }

  /// Solve constrained QP:
  ///   min_dq  0.5 * ||W (J dq - v_des)||^2 + 0.5 * lambda^2 * ||dq||^2
  ///           + 0.5 * w_p * ||dq - k_p * (q_nom - q)||^2
  ///   s.t.    l <= dq <= u  (intersection of pos, vel, acc limits over dt_sec)
  [[nodiscard]] QpIkResult solve_twist(
    const ArmKinematics & kinematics,
    const JointVec & q,
    const JointVec & dq_prev,
    const TwistVec & v_des,
    const JointVec & q_nominal,
    double dt_sec) const noexcept;

  /// Compute Cartesian pose error twist and solve constrained differential IK.
  [[nodiscard]] QpIkResult solve_pose_step(
    const ArmKinematics & kinematics,
    const JointVec & q,
    const JointVec & dq_prev,
    const Eigen::Vector3d & target_pos,
    const Eigen::Quaterniond & target_quat,
    const JointVec & q_nominal,
    double dt_sec) const noexcept;

private:
  QpIkConfig cfg_{};
};

}  // namespace teleop::control
