#pragma once

#include <Eigen/Dense>
#include <Eigen/Geometry>

#include <algorithm>
#include <cmath>

#include "hal/robot_profile.hpp"

namespace teleop::safety
{

struct WorkspaceConfig
{
  Eigen::Vector3d min_bound{0.15, -0.45, 0.05};
  Eigen::Vector3d max_bound{0.75, 0.45, 0.85};
  double virtual_table_z{0.05};
  double max_reach_radius{0.92};
  Eigen::Vector3d shoulder_origin{0.0, 0.0, 0.22};
  double max_linear_speed{0.50};   // m/s
  double max_angular_speed{1.50};  // rad/s

  static WorkspaceConfig from_spec(const hal::WorkspaceBoundsSpec & spec) noexcept
  {
    WorkspaceConfig cfg{};
    cfg.min_bound = Eigen::Vector3d(spec.min_bound[0], spec.min_bound[1], spec.min_bound[2]);
    cfg.max_bound = Eigen::Vector3d(spec.max_bound[0], spec.max_bound[1], spec.max_bound[2]);
    cfg.virtual_table_z = spec.virtual_table_z;
    cfg.max_reach_radius = spec.max_reach_radius;
    cfg.shoulder_origin = Eigen::Vector3d(
      spec.shoulder_origin[0], spec.shoulder_origin[1], spec.shoulder_origin[2]);
    cfg.max_linear_speed = spec.max_linear_speed;
    cfg.max_angular_speed = spec.max_angular_speed;
    return cfg;
  }
};

struct GuardResult
{
  Eigen::Vector3d position{Eigen::Vector3d::Zero()};
  Eigen::Quaterniond orientation{Eigen::Quaterniond::Identity()};
  bool clamped{false};
};

/// Enforces hard 3D Cartesian bounding box, virtual tabletop plane, spherical reach,
/// and per-step linear/angular slew limits. Zero heap allocations.
class WorkspaceGuard
{
public:
  explicit WorkspaceGuard(const WorkspaceConfig & cfg = WorkspaceConfig{}) noexcept : cfg_(cfg) {}
  explicit WorkspaceGuard(const hal::WorkspaceBoundsSpec & spec) noexcept
  : cfg_(WorkspaceConfig::from_spec(spec))
  {
  }

  void set_config(const WorkspaceConfig & cfg) noexcept { cfg_ = cfg; }
  void set_bounds(const hal::WorkspaceBoundsSpec & spec) noexcept
  {
    cfg_ = WorkspaceConfig::from_spec(spec);
  }
  [[nodiscard]] const WorkspaceConfig & config() const noexcept { return cfg_; }

  [[nodiscard]] bool is_inside(const Eigen::Vector3d & pos) const noexcept
  {
    const double z_floor = std::max(cfg_.min_bound.z(), cfg_.virtual_table_z);
    if (pos.x() < cfg_.min_bound.x() || pos.x() > cfg_.max_bound.x() ||
      pos.y() < cfg_.min_bound.y() || pos.y() > cfg_.max_bound.y() ||
      pos.z() < z_floor || pos.z() > cfg_.max_bound.z())
    {
      return false;
    }
    return (pos - cfg_.shoulder_origin).norm() <= cfg_.max_reach_radius + 1e-9;
  }

  [[nodiscard]] Eigen::Vector3d clamp_position(
    const Eigen::Vector3d & pos, bool * out_clamped = nullptr) const noexcept
  {
    bool clamped = false;
    const double z_floor = std::max(cfg_.min_bound.z(), cfg_.virtual_table_z);

    Eigen::Vector3d out = pos;
    const Eigen::Vector3d box_min(cfg_.min_bound.x(), cfg_.min_bound.y(), z_floor);

    for (int iter = 0; iter < 16; ++iter) {
      for (int i = 0; i < 3; ++i) {
        const double c = std::clamp(out(i), box_min(i), cfg_.max_bound(i));
        if (std::abs(c - out(i)) > 1e-12) {
          clamped = true;
        }
        out(i) = c;
      }

      if (cfg_.max_reach_radius > 0.0) {
        const Eigen::Vector3d rel = out - cfg_.shoulder_origin;
        const double dist = rel.norm();
        if (dist > cfg_.max_reach_radius && dist > 1e-9) {
          out = cfg_.shoulder_origin + rel * (cfg_.max_reach_radius / dist);
          clamped = true;
        }
      }

      if (is_inside(out)) {
        break;
      }
    }

    // Re-assert virtual table plane and box bounds after final projection.
    for (int i = 0; i < 3; ++i) {
      const double c = std::clamp(out(i), box_min(i), cfg_.max_bound(i));
      if (std::abs(c - out(i)) > 1e-12) {
        clamped = true;
      }
      out(i) = c;
    }

    if (out_clamped != nullptr) {
      *out_clamped = clamped;
    }
    return out;
  }

  [[nodiscard]] GuardResult clamp_pose(
    const Eigen::Vector3d & desired_pos,
    const Eigen::Quaterniond & desired_quat,
    const Eigen::Vector3d & prev_pos,
    const Eigen::Quaterniond & prev_quat,
    double dt_sec) const noexcept
  {
    GuardResult res{};
    bool pos_clamped = false;
    Eigen::Vector3d bounded = clamp_position(desired_pos, &pos_clamped);

    const double safe_dt = std::max(dt_sec, 1e-4);
    const double max_step = cfg_.max_linear_speed * safe_dt;
    const Eigen::Vector3d delta = bounded - prev_pos;
    const double delta_norm = delta.norm();
    if (delta_norm > max_step && delta_norm > 1e-9) {
      bounded = prev_pos + delta * (max_step / delta_norm);
      // Re-clamp in case prev_pos was slightly outside before recovery.
      bounded = clamp_position(bounded, &pos_clamped);
      pos_clamped = true;
    }

    Eigen::Quaterniond q_prev = prev_quat.normalized();
    Eigen::Quaterniond q_des = desired_quat.normalized();
    if (q_des.coeffs().dot(q_prev.coeffs()) < 0.0) {
      q_des.coeffs() = -q_des.coeffs();
    }

    const Eigen::AngleAxisd aa(q_des * q_prev.conjugate());
    const double max_ang = cfg_.max_angular_speed * safe_dt;
    if (std::abs(aa.angle()) > max_ang && std::abs(aa.angle()) > 1e-9) {
      const double t = max_ang / std::abs(aa.angle());
      res.orientation = q_prev.slerp(t, q_des).normalized();
    } else {
      res.orientation = q_des;
    }

    res.position = bounded;
    res.clamped = pos_clamped;
    return res;
  }

  [[nodiscard]] Eigen::Matrix<double, 6, 1> clamp_twist(
    const Eigen::Matrix<double, 6, 1> & twist) const noexcept
  {
    Eigen::Matrix<double, 6, 1> out = twist;
    const double lin = out.head<3>().norm();
    if (lin > cfg_.max_linear_speed && lin > 1e-9) {
      out.head<3>() *= (cfg_.max_linear_speed / lin);
    }
    const double ang = out.tail<3>().norm();
    if (ang > cfg_.max_angular_speed && ang > 1e-9) {
      out.tail<3>() *= (cfg_.max_angular_speed / ang);
    }
    return out;
  }

private:
  WorkspaceConfig cfg_{};
};

}  // namespace teleop::safety
