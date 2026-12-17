#include <gtest/gtest.h>

#include <Eigen/Dense>
#include <Eigen/Geometry>
#include <cmath>

#include "control/kinematics.hpp"
#include "control/qp_ik_solver.hpp"

using teleop::control::ArmKinematics;
using teleop::control::JointVec;
using teleop::control::QpIkSolver;
using teleop::control::TwistVec;

TEST(QpIkSolverTest, ForwardKinematicsAndJacobianMatchFiniteDifferences)
{
  const ArmKinematics kin = ArmKinematics::playground_six_dof();
  const Eigen::Isometry3d tf_zero = kin.forward_kinematics(JointVec::Zero());
  EXPECT_NEAR(tf_zero.translation().x(), 0.53, 1e-9);
  EXPECT_NEAR(tf_zero.translation().y(), 0.0, 1e-9);
  EXPECT_NEAR(tf_zero.translation().z(), 0.57, 1e-9);

  const JointVec q = ArmKinematics::ready_pose();
  const auto J = kin.geometric_jacobian(q);
  const Eigen::Isometry3d tf0 = kin.forward_kinematics(q);

  constexpr double kEps = 1e-6;
  for (int i = 0; i < 6; ++i) {
    JointVec qp = q;
    JointVec qm = q;
    qp(i) += kEps;
    qm(i) -= kEps;
    const Eigen::Vector3d dp =
      (kin.forward_kinematics(qp).translation() - kin.forward_kinematics(qm).translation()) /
      (2.0 * kEps);
    EXPECT_NEAR(J(0, i), dp.x(), 1e-5);
    EXPECT_NEAR(J(1, i), dp.y(), 1e-5);
    EXPECT_NEAR(J(2, i), dp.z(), 1e-5);
  }
  (void)tf0;
}

TEST(QpIkSolverTest, ZeroHeapAllocationsAndSingularityDamping)
{
  const ArmKinematics kin = ArmKinematics::playground_six_dof();
  const QpIkSolver solver;
  const JointVec q_nom = ArmKinematics::ready_pose();

  // Prove zero dynamic memory allocations inside Eigen during IK solve.
  Eigen::internal::set_is_malloc_allowed(false);

  const JointVec q_sing = ArmKinematics::singular_pose();
  TwistVec v_des = TwistVec::Zero();
  v_des(0) = 0.25;
  v_des(2) = -0.25;

  const auto res_sing = solver.solve_twist(kin, q_sing, JointVec::Zero(), v_des, q_nom, 0.002);
  EXPECT_TRUE(res_sing.singularity_damped);
  EXPECT_GT(res_sing.damping_used, 0.01);
  for (int i = 0; i < 6; ++i) {
    const auto idx = static_cast<std::size_t>(i);
    EXPECT_LE(std::abs(res_sing.dq(i)), kin.limits().dq_max[idx] + 1e-9);
    EXPECT_GE(res_sing.q_next(i), kin.limits().q_min[idx] - 1e-9);
    EXPECT_LE(res_sing.q_next(i), kin.limits().q_max[idx] + 1e-9);
  }

  // Test pose tracking step near joint limit with acceleration constraint active.
  JointVec q_edge = q_nom;
  q_edge(0) = kin.limits().q_max[0] - 0.001;
  const Eigen::Isometry3d tf = kin.forward_kinematics(q_edge);
  const auto res_lim = solver.solve_pose_step(
    kin, q_edge, JointVec::Zero(),
    tf.translation() + Eigen::Vector3d(0.0, 0.3, 0.0),
    Eigen::Quaterniond(tf.linear()),
    q_nom, 0.002);
  EXPECT_GE(res_lim.q_next(0), kin.limits().q_min[0] - 1e-9);
  EXPECT_LE(res_lim.q_next(0), kin.limits().q_max[0] + 1e-9);

  // Test coupled QP redistribution & acceleration bounds when Joint 0 is pinned at q_max[0].
  JointVec q_pinned = q_nom;
  q_pinned(0) = kin.limits().q_max[0];
  JointVec dq_prev = JointVec::Zero();
  TwistVec v_push = TwistVec::Zero();
  v_push(1) = 0.4;
  v_push(2) = 0.3;
  constexpr double kDt = 0.002;
  const auto res_qp = solver.solve_twist(kin, q_pinned, dq_prev, v_push, q_nom, kDt);
  EXPECT_TRUE(res_qp.limit_active);
  EXPECT_LE(res_qp.dq(0), 1e-9);
  for (int i = 0; i < 6; ++i) {
    const auto idx = static_cast<std::size_t>(i);
    EXPECT_LE(std::abs(res_qp.dq(i) - dq_prev(i)), kin.limits().ddq_max[idx] * kDt + 1e-9);
    EXPECT_LE(std::abs(res_qp.dq(i)), kin.limits().dq_max[idx] + 1e-9);
    EXPECT_GE(res_qp.q_next(i), kin.limits().q_min[idx] - 1e-9);
    EXPECT_LE(res_qp.q_next(i), kin.limits().q_max[idx] + 1e-9);
  }

  Eigen::internal::set_is_malloc_allowed(true);
}
