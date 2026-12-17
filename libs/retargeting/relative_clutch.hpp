#pragma once

#include <Eigen/Dense>
#include <Eigen/Geometry>

#include <algorithm>
#include <cmath>

namespace teleop::retargeting
{

struct PoseSE3
{
  Eigen::Vector3d position{Eigen::Vector3d::Zero()};
  Eigen::Quaterniond orientation{Eigen::Quaterniond::Identity()};
};

/// Relative SE(3) pose mapper with rising-edge clutch anchoring and motion scaling.
/// Guarantees zero discontinuous jump when engaging or re-clutching.
class RelativeClutch
{
public:
  void disengage() noexcept { engaged_ = false; }

  void reanchor(const PoseSE3 & operator_pose, const PoseSE3 & robot_pose) noexcept
  {
    op_anchor_.position = operator_pose.position;
    op_anchor_.orientation = operator_pose.orientation.normalized();
    robot_anchor_.position = robot_pose.position;
    robot_anchor_.orientation = robot_pose.orientation.normalized();
    engaged_ = true;
  }

  /// Update clutch state and compute target robot SE(3) pose.
  /// On rising edge (was disengaged, now engage=true), captures anchors and returns robot_pose.
  [[nodiscard]] PoseSE3 update(
    bool engage,
    const PoseSE3 & operator_pose,
    const PoseSE3 & current_robot_pose,
    double motion_scale = 1.0) noexcept
  {
    if (!engage) {
      engaged_ = false;
      return current_robot_pose;
    }

    if (!engaged_) {
      reanchor(operator_pose, current_robot_pose);
      return robot_anchor_;
    }

    const double scale = std::clamp(motion_scale, 0.05, 3.0);

    PoseSE3 target{};
    target.position =
      robot_anchor_.position + scale * (operator_pose.position - op_anchor_.position);

    Eigen::Quaterniond q_op = operator_pose.orientation.normalized();
    if (q_op.coeffs().dot(op_anchor_.orientation.coeffs()) < 0.0) {
      q_op.coeffs() = -q_op.coeffs();
    }

    const Eigen::Quaterniond q_delta = (q_op * op_anchor_.orientation.conjugate()).normalized();
    const Eigen::AngleAxisd aa_delta(q_delta);
    const Eigen::Quaterniond q_scaled(
      Eigen::AngleAxisd(aa_delta.angle() * scale, aa_delta.axis()));

    target.orientation = (q_scaled * robot_anchor_.orientation).normalized();
    return target;
  }

  [[nodiscard]] bool is_engaged() const noexcept { return engaged_; }
  [[nodiscard]] const PoseSE3 & operator_anchor() const noexcept { return op_anchor_; }
  [[nodiscard]] const PoseSE3 & robot_anchor() const noexcept { return robot_anchor_; }

private:
  bool engaged_{false};
  PoseSE3 op_anchor_{};
  PoseSE3 robot_anchor_{};
};

}  // namespace teleop::retargeting
