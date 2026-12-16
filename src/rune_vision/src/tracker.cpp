#include "rune_vision/tracker.hpp"

#include <algorithm>
#include <cmath>

namespace rv {

namespace {
// 保持的观测窗口（秒）与判定阈值
constexpr double kWindow = 1.0;
constexpr double kMaxGap = 0.35;        // 帧间隔超过它，认为追踪断了
constexpr double kMaxAngleJump = 1.0;   // rad，相邻帧角度跳变超过它，认为换了靶或被误检
constexpr double kMaxRadiusJump = 0.05; // m，半径跳变超过它，同上
}  // namespace

void RuneTracker::reset()
{
  samples_.clear();
  omega_ = 0.0;
  span_ = 0.0;
  radius_ = 0.0;
  y_ = 0.0;
  have_prev_ = false;
  last_theta_ = 0.0;
  last_time_ = 0.0;
  last_radius_ = 0.0;
}

void RuneTracker::add(const V3 & p, double t)
{
  const double dx = p.x - kHubX;
  const double dz = p.z - kHubZ;
  const double r = std::hypot(dx, dz);
  const double theta = std::atan2(dz, dx);

  // 跳变 / 断帧检查：命中后换了待激活靶、或者 PnP 出了野值，都从零重来
  if (have_prev_) {
    const double dt = t - last_time_;
    if (dt <= 0.0 || dt > kMaxGap) {
      samples_.clear();
      omega_ = 0.0;
    } else if (std::fabs(r - last_radius_) > kMaxRadiusJump) {
      samples_.clear();
      omega_ = 0.0;
    } else {
      double d = theta - last_theta_;
      while (d > kPi) d -= 2.0 * kPi;
      while (d < -kPi) d += 2.0 * kPi;
      if (std::fabs(d) > kMaxAngleJump) {
        samples_.clear();
        omega_ = 0.0;
      }
    }
  }

  // 展开到连续角度
  double unwrapped = theta;
  if (!samples_.empty()) {
    double d = theta - samples_.back().theta;
    while (d > kPi) d -= 2.0 * kPi;
    while (d < -kPi) d += 2.0 * kPi;
    unwrapped = samples_.back().theta + d;
  }

  samples_.push_back({t, unwrapped});
  while (!samples_.empty() && samples_.front().t < t - kWindow) {
    samples_.pop_front();
  }

  // 最小二乘拟合斜率（角速度）
  const std::size_t n = samples_.size();
  if (n >= 3) {
    double mean_t = 0.0, mean_th = 0.0;
    for (const auto & s : samples_) {
      mean_t += s.t;
      mean_th += s.theta;
    }
    mean_t /= static_cast<double>(n);
    mean_th /= static_cast<double>(n);
    double num = 0.0, den = 0.0;
    for (const auto & s : samples_) {
      const double dt = s.t - mean_t;
      num += dt * (s.theta - mean_th);
      den += dt * dt;
    }
    omega_ = den > 1e-12 ? num / den : 0.0;
    span_ = samples_.back().t - samples_.front().t;
  } else {
    omega_ = 0.0;
    span_ = 0.0;
  }

  radius_ = r;
  y_ = p.y;
  have_prev_ = true;
  last_theta_ = theta;
  last_time_ = t;
  last_radius_ = r;
}

V3 RuneTracker::predict(double dt) const
{
  if (samples_.empty()) {
    return {};
  }
  const double theta = samples_.back().theta + omega_ * dt;
  return {kHubX + radius_ * std::cos(theta), y_, kHubZ + radius_ * std::sin(theta)};
}

}  // namespace rv
