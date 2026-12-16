// 第 4 题用：从若干帧的 PnP 世界坐标里估计靶心绕轮毂轴的角速度，并预测未来位置。
//
// 能量机关的五块靶都挂在轮毂上，绕世界 +Y 轴旋转，靶心到轮毂轴的半径恒定。
// 只要拿到连续几帧靶心的世界坐标（视觉解算出来的，不依赖裁判话题），就能拟合出
// 当前角速度 omega，再按飞行时间把目标点往前推 —— 小/大能量机关要靠这个提前量。
#pragma once

#include <deque>

#include "rune_vision/geometry.hpp"

namespace rv {

class RuneTracker {
public:
  // 轮毂转轴（世界系，来自能量机关模型：hub_blue_joint 位于 (0,-0.116,0.928)，
  // 靶面在 y=-0.116 平面内，绕 +Y 轴转动）。这里只需要 X-Z 平面内的轴心。
  static constexpr double kHubX = 0.0;
  static constexpr double kHubZ = 0.928;

  void reset();

  // 喂一帧观测：靶心世界坐标 + 该帧的仿真时刻（秒）
  void add(const V3 & p, double t);

  bool have() const { return !samples_.empty(); }
  // 至少 3 帧、时间跨度 ≥0.15 s 才认为角速度可信
  bool ok() const { return samples_.size() >= 3 && span_ >= 0.15; }
  double omega() const { return omega_; }
  double span() const { return span_; }
  double last_time() const { return samples_.empty() ? 0.0 : samples_.back().t; }
  double radius() const { return radius_; }

  // dt 秒后靶心的预测世界坐标
  V3 predict(double dt) const;

private:
  struct Sample {
    double t;
    double theta;  // 已展开（unwrap）的极角，atan2(dz, dx)
  };

  std::deque<Sample> samples_;
  double omega_{0.0};
  double span_{0.0};
  double radius_{0.0};
  double y_{0.0};
  bool have_prev_{false};
  double last_theta_{0.0};
  double last_time_{0.0};
  double last_radius_{0.0};
};

}  // namespace rv
