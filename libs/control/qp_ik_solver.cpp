#include "control/qp_ik_solver.hpp"

#include <algorithm>
#include <cmath>

namespace teleop::control
{
namespace
{

using JointMat = Eigen::Matrix<double, hal::kMaxJoints, hal::kMaxJoints>;
using TwistMat = Eigen::Matrix<double, 6, 6>;

void compute_joint_velocity_bounds(
  const hal::JointLimits & lim,
  std::size_t dof,
  const JointVec & q,
  const JointVec & dq_prev,
  double dt,
  JointVec & l_out,
  JointVec & u_out) noexcept
{
  const int n = static_cast<int>(std::clamp<std::size_t>(dof, 1U, hal::kMaxJoints));
  for (int i = 0; i < n; ++i) {
    const auto idx = static_cast<std::size_t>(i);
    const double dq_max = std::max(0.01, lim.dq_max[idx]);
    const double ddq_max = std::max(0.1, lim.ddq_max[idx]);

    const double l_vel = -dq_max;
    const double u_vel = dq_max;
    const double l_acc = dq_prev(i) - ddq_max * dt;
    const double u_acc = dq_prev(i) + ddq_max * dt;

    const double l_va = std::max(l_vel, l_acc);
    const double u_va = std::min(u_vel, u_acc);

    const double l_pos = (lim.q_min[idx] - q(i)) / dt;
    const double u_pos = (lim.q_max[idx] - q(i)) / dt;

    double l_i = std::max(l_va, l_pos);
    double u_i = std::min(u_va, u_pos);

    if (l_i > u_i) {
      // Joint is already at/beyond a limit or cannot brake in 1 step; move toward [q_min, q_max].
      if (q(i) >= lim.q_max[idx]) {
        l_i = u_i = std::clamp(l_pos, l_va, u_va);
      } else if (q(i) <= lim.q_min[idx]) {
        l_i = u_i = std::clamp(u_pos, l_va, u_va);
      } else {
        const double mid = 0.5 * (l_va + u_va);
        l_i = u_i = mid;
      }
    }

    l_out(i) = l_i;
    u_out(i) = u_i;
  }
  for (int i = n; i < static_cast<int>(hal::kMaxJoints); ++i) {
    l_out(i) = 0.0;
    u_out(i) = 0.0;
  }
}

}  // namespace

QpIkResult QpIkSolver::solve_twist(
  const ArmKinematics & kinematics,
  const JointVec & q,
  const JointVec & dq_prev,
  const TwistVec & v_des,
  const JointVec & q_nominal,
  double dt_sec) const noexcept
{
  QpIkResult res{};
  const double dt = std::max(dt_sec, 1e-4);
  const int n = static_cast<int>(std::clamp<std::size_t>(kinematics.dof(), 1U, hal::kMaxJoints));

  const JacobianMat J = kinematics.geometric_jacobian(q);

  // Compute singular values of J from eigenvalues of J*J^T using stack-only SelfAdjointEigenSolver.
  const TwistMat JJT = J * J.transpose();
  Eigen::SelfAdjointEigenSolver<TwistMat> eig(JJT, Eigen::EigenvaluesOnly);
  const auto & evals = eig.eigenvalues();  // Sorted ascending.
  res.sigma_min = std::sqrt(std::max(0.0, evals(0)));

  double manip_sq = 1.0;
  for (int i = 0; i < 6; ++i) {
    manip_sq *= std::max(0.0, evals(i));
  }
  res.manipulability = std::sqrt(manip_sq);

  // Chiaverini smooth singularity damping.
  double lambda = cfg_.lambda_min;
  if (cfg_.sigma_threshold > 1e-6 && res.sigma_min < cfg_.sigma_threshold) {
    const double ratio = res.sigma_min / cfg_.sigma_threshold;
    const double extra = (cfg_.lambda_max * cfg_.lambda_max - cfg_.lambda_min * cfg_.lambda_min);
    lambda = std::sqrt(
      cfg_.lambda_min * cfg_.lambda_min + std::max(0.0, extra) * (1.0 - ratio * ratio));
    res.singularity_damped = true;
  }
  res.damping_used = lambda;

  TwistVec w_diag;
  w_diag << cfg_.pos_weight, cfg_.pos_weight, cfg_.pos_weight,
    cfg_.rot_weight, cfg_.rot_weight, cfg_.rot_weight;
  const TwistMat W2 = w_diag.cwiseProduct(w_diag).asDiagonal();

  const double reg = lambda * lambda + cfg_.posture_weight;
  const JointMat H = J.transpose() * W2 * J + reg * JointMat::Identity();
  JointVec dq_posture = cfg_.posture_gain * (q_nominal - q);
  for (int i = n; i < static_cast<int>(hal::kMaxJoints); ++i) {
    dq_posture(i) = 0.0;
  }
  const JointVec g = -(J.transpose() * (W2 * v_des) + cfg_.posture_weight * dq_posture);

  JointVec l;
  JointVec u;
  compute_joint_velocity_bounds(kinematics.limits(), kinematics.dof(), q, dq_prev, dt, l, u);

  // Unconstrained fast path via LDLT.
  JointVec dq = H.ldlt().solve(-g);
  bool feasible = true;
  for (int i = 0; i < n; ++i) {
    if (dq(i) < l(i) - 1e-12 || dq(i) > u(i) + 1e-12) {
      feasible = false;
      break;
    }
  }

  if (feasible) {
    for (int i = 0; i < n; ++i) {
      dq(i) = std::clamp(dq(i), l(i), u(i));
    }
    for (int i = n; i < static_cast<int>(hal::kMaxJoints); ++i) {
      dq(i) = 0.0;
    }
    res.qp_iters = 0;
  } else {
    res.limit_active = true;
    // Warm-start Projected Gauss-Seidel (coordinate descent) on strictly convex box QP.
    for (int i = 0; i < n; ++i) {
      dq(i) = std::clamp(dq_prev(i), l(i), u(i));
    }
    for (int i = n; i < static_cast<int>(hal::kMaxJoints); ++i) {
      dq(i) = 0.0;
    }
    for (int iter = 0; iter < cfg_.max_qp_iters; ++iter) {
      double max_step = 0.0;
      for (int i = 0; i < n; ++i) {
        const double diag = std::max(H(i, i), 1e-12);
        const double r_i = H.row(i).dot(dq) + g(i) - diag * dq(i);
        const double next_i = std::clamp(-r_i / diag, l(i), u(i));
        max_step = std::max(max_step, std::abs(next_i - dq(i)));
        dq(i) = next_i;
      }
      res.qp_iters = iter + 1;
      if (max_step < cfg_.qp_tol) {
        break;
      }
    }
  }

  res.dq = dq;
  res.q_next = kinematics.clamp_joints(q + dq * dt);
  return res;
}

QpIkResult QpIkSolver::solve_pose_step(
  const ArmKinematics & kinematics,
  const JointVec & q,
  const JointVec & dq_prev,
  const Eigen::Vector3d & target_pos,
  const Eigen::Quaterniond & target_quat,
  const JointVec & q_nominal,
  double dt_sec) const noexcept
{
  const Eigen::Isometry3d tf = kinematics.forward_kinematics(q);
  const Eigen::Vector3d pos_err = target_pos - tf.translation();

  Eigen::Quaterniond q_cur(tf.linear());
  q_cur.normalize();
  Eigen::Quaterniond q_tgt = target_quat.normalized();
  if (q_tgt.coeffs().dot(q_cur.coeffs()) < 0.0) {
    q_tgt.coeffs() = -q_tgt.coeffs();
  }
  const Eigen::Quaterniond q_err = (q_tgt * q_cur.conjugate()).normalized();
  const Eigen::AngleAxisd aa_err(q_err);
  const Eigen::Vector3d rot_err = aa_err.angle() * aa_err.axis();

  Eigen::Vector3d v_lin = cfg_.kp_pos * pos_err;
  const double lin_norm = v_lin.norm();
  if (lin_norm > cfg_.max_linear_twist && lin_norm > 1e-9) {
    v_lin *= (cfg_.max_linear_twist / lin_norm);
  }

  Eigen::Vector3d v_ang = cfg_.kp_rot * rot_err;
  const double ang_norm = v_ang.norm();
  if (ang_norm > cfg_.max_angular_twist && ang_norm > 1e-9) {
    v_ang *= (cfg_.max_angular_twist / ang_norm);
  }

  TwistVec v_des;
  v_des.head<3>() = v_lin;
  v_des.tail<3>() = v_ang;
  return solve_twist(kinematics, q, dq_prev, v_des, q_nominal, dt_sec);
}

}  // namespace teleop::control
