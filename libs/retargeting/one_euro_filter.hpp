#pragma once

#include <Eigen/Dense>
#include <Eigen/Geometry>

#include <algorithm>
#include <cmath>

namespace teleop::retargeting
{

struct OneEuroConfig
{
  double min_cutoff{1.5};  // Hz
  double beta{0.05};       // Speed coefficient
  double d_cutoff{1.0};    // Derivative cutoff Hz
};

namespace detail
{
inline constexpr double kTwoPi = 6.28318530717958647692;

[[nodiscard]] inline double smoothing_alpha(double cutoff_hz, double dt_sec) noexcept
{
  const double safe_dt = std::max(dt_sec, 1e-6);
  const double safe_cutoff = std::max(cutoff_hz, 1e-4);
  const double tau = 1.0 / (kTwoPi * safe_cutoff);
  return 1.0 / (1.0 + tau / safe_dt);
}
}  // namespace detail

/// Scalar 1-Euro low-pass filter with speed-adaptive cutoff (zero heap allocations).
class OneEuroFilter
{
public:
  explicit OneEuroFilter(const OneEuroConfig & cfg = OneEuroConfig{}) noexcept : cfg_(cfg) {}

  void set_config(const OneEuroConfig & cfg) noexcept { cfg_ = cfg; }
  void reset() noexcept { initialized_ = false; }

  [[nodiscard]] double filter(double x, double dt_sec) noexcept
  {
    if (!initialized_) {
      x_hat_ = x;
      dx_hat_ = 0.0;
      initialized_ = true;
      return x_hat_;
    }

    const double safe_dt = std::max(dt_sec, 1e-6);
    const double dx = (x - x_hat_) / safe_dt;
    const double alpha_d = detail::smoothing_alpha(cfg_.d_cutoff, safe_dt);
    dx_hat_ = alpha_d * dx + (1.0 - alpha_d) * dx_hat_;

    const double cutoff = cfg_.min_cutoff + cfg_.beta * std::abs(dx_hat_);
    const double alpha = detail::smoothing_alpha(cutoff, safe_dt);
    x_hat_ = alpha * x + (1.0 - alpha) * x_hat_;
    return x_hat_;
  }

private:
  OneEuroConfig cfg_{};
  bool initialized_{false};
  double x_hat_{0.0};
  double dx_hat_{0.0};
};

/// Isotropic 3D 1-Euro filter using Euclidean speed for adaptive cutoff.
class OneEuroFilter3D
{
public:
  explicit OneEuroFilter3D(const OneEuroConfig & cfg = OneEuroConfig{}) noexcept : cfg_(cfg) {}

  void set_config(const OneEuroConfig & cfg) noexcept { cfg_ = cfg; }
  void reset() noexcept { initialized_ = false; }

  [[nodiscard]] Eigen::Vector3d filter(const Eigen::Vector3d & x, double dt_sec) noexcept
  {
    if (!initialized_) {
      x_hat_ = x;
      dx_hat_.setZero();
      initialized_ = true;
      return x_hat_;
    }

    const double safe_dt = std::max(dt_sec, 1e-6);
    const Eigen::Vector3d dx = (x - x_hat_) / safe_dt;
    const double alpha_d = detail::smoothing_alpha(cfg_.d_cutoff, safe_dt);
    dx_hat_ = alpha_d * dx + (1.0 - alpha_d) * dx_hat_;

    const double cutoff = cfg_.min_cutoff + cfg_.beta * dx_hat_.norm();
    const double alpha = detail::smoothing_alpha(cutoff, safe_dt);
    x_hat_ = alpha * x + (1.0 - alpha) * x_hat_;
    return x_hat_;
  }

private:
  OneEuroConfig cfg_{};
  bool initialized_{false};
  Eigen::Vector3d x_hat_{Eigen::Vector3d::Zero()};
  Eigen::Vector3d dx_hat_{Eigen::Vector3d::Zero()};
};

/// Hemisphere-consistent 1-Euro orientation filter on SO(3) via adaptive SLERP.
class OneEuroOrientationFilter
{
public:
  explicit OneEuroOrientationFilter(const OneEuroConfig & cfg = OneEuroConfig{}) noexcept
  : cfg_(cfg)
  {
  }

  void set_config(const OneEuroConfig & cfg) noexcept { cfg_ = cfg; }
  void reset() noexcept { initialized_ = false; }

  [[nodiscard]] Eigen::Quaterniond filter(
    const Eigen::Quaterniond & q_raw, double dt_sec) noexcept
  {
    Eigen::Quaterniond q = q_raw.normalized();
    if (!initialized_) {
      q_hat_ = q;
      speed_hat_ = 0.0;
      initialized_ = true;
      return q_hat_;
    }

    if (q.coeffs().dot(q_hat_.coeffs()) < 0.0) {
      q.coeffs() = -q.coeffs();
    }

    const double safe_dt = std::max(dt_sec, 1e-6);
    const Eigen::AngleAxisd delta(q * q_hat_.conjugate());
    const double omega = std::abs(delta.angle()) / safe_dt;

    const double alpha_d = detail::smoothing_alpha(cfg_.d_cutoff, safe_dt);
    speed_hat_ = alpha_d * omega + (1.0 - alpha_d) * speed_hat_;

    const double cutoff = cfg_.min_cutoff + cfg_.beta * speed_hat_;
    const double alpha = detail::smoothing_alpha(cutoff, safe_dt);
    q_hat_ = q_hat_.slerp(alpha, q).normalized();
    return q_hat_;
  }

private:
  OneEuroConfig cfg_{};
  bool initialized_{false};
  Eigen::Quaterniond q_hat_{Eigen::Quaterniond::Identity()};
  double speed_hat_{0.0};
};

}  // namespace teleop::retargeting
