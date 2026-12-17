#include <gtest/gtest.h>

#include <Eigen/Dense>
#include <Eigen/Geometry>

#include "safety/workspace_guard.hpp"

using teleop::safety::WorkspaceConfig;
using teleop::safety::WorkspaceGuard;

TEST(WorkspaceGuardTest, ClampsBoxAndVirtualTablePlane)
{
  WorkspaceGuard guard;

  bool clamped = false;
  const Eigen::Vector3d below_table(0.45, 0.0, -0.10);
  const Eigen::Vector3d res = guard.clamp_position(below_table, &clamped);
  EXPECT_TRUE(clamped);
  EXPECT_GE(res.z(), 0.05);
  EXPECT_TRUE(guard.is_inside(res));

  const Eigen::Vector3d outside_box(1.5, -1.2, 2.0);
  const Eigen::Vector3d res2 = guard.clamp_position(outside_box, &clamped);
  EXPECT_TRUE(clamped);
  EXPECT_LE(res2.x(), 0.75 + 1e-9);
  EXPECT_GE(res2.y(), -0.45 - 1e-9);
  EXPECT_LE(res2.z(), 0.85 + 1e-9);
  EXPECT_TRUE(guard.is_inside(res2));
}

TEST(WorkspaceGuardTest, EnforcesSphericalReachAndSlewLimit)
{
  WorkspaceConfig cfg;
  cfg.max_reach_radius = 0.60;
  cfg.max_linear_speed = 0.50;
  WorkspaceGuard guard(cfg);

  const Eigen::Vector3d prev(0.40, 0.0, 0.30);
  const Eigen::Vector3d far_target(0.75, 0.45, 0.85);
  const auto res = guard.clamp_pose(
    far_target, Eigen::Quaterniond::Identity(), prev, Eigen::Quaterniond::Identity(), 0.01);

  EXPECT_TRUE(res.clamped);
  EXPECT_LE((res.position - prev).norm(), 0.50 * 0.01 + 1e-9);
  EXPECT_LE((res.position - cfg.shoulder_origin).norm(), cfg.max_reach_radius + 1e-9);
}

TEST(WorkspaceGuardTest, SimultaneousBoxAndSphereIntersectionInvariant)
{
  WorkspaceConfig cfg;
  cfg.min_bound = Eigen::Vector3d(0.20, -0.30, 0.10);
  cfg.max_bound = Eigen::Vector3d(0.80, 0.30, 0.80);
  cfg.virtual_table_z = 0.12;
  cfg.max_reach_radius = 0.65;
  cfg.shoulder_origin = Eigen::Vector3d(0.0, 0.0, 0.22);
  WorkspaceGuard guard(cfg);

  const std::array<Eigen::Vector3d, 4> corners{{
    Eigen::Vector3d(-0.5, -0.9, -0.3),
    Eigen::Vector3d(1.2, 0.9, -0.2),
    Eigen::Vector3d(0.1, 0.8, 1.2),
    Eigen::Vector3d(0.9, -0.8, 0.0),
  }};

  for (const auto & pt : corners) {
    bool clamped = false;
    const Eigen::Vector3d out = guard.clamp_position(pt, &clamped);
    EXPECT_TRUE(clamped);
    EXPECT_GE(out.z(), cfg.virtual_table_z - 1e-9);
    EXPECT_TRUE(guard.is_inside(out));
  }
}
