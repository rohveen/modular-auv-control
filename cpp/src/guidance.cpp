#include "auv/guidance.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

#include "auv/frames.hpp"

namespace auv {

LOSGuidance::LOSGuidance(std::vector<Vec3> waypoints, const GuidanceParams& params)
    : waypoints_(std::move(waypoints)), p_(params) {
  if (waypoints_.empty()) throw std::invalid_argument("LOSGuidance needs at least one waypoint");
  if (p_.max_depth_rate < 0.0) throw std::invalid_argument("max_depth_rate must not be negative");
}

double LOSGuidance::limited_depth(double z_target, double dt) {
  if (!last_z_d_) last_z_d_ = z_target;
  const double max_step = p_.max_depth_rate * dt;  // >= 0: dt is clamped at 0 by the caller
  const double step = std::clamp(z_target - *last_z_d_, -max_step, max_step);
  last_z_d_ = *last_z_d_ + step;
  return *last_z_d_;
}

GuidanceOutput LOSGuidance::update(const Measurement& meas) {
  // The step size comes from the measurement timestamps, so the depth rate limit holds for any
  // loop rate.
  const double dt = last_t_ ? std::max(0.0, meas.t - *last_t_) : 0.0;
  last_t_ = meas.t;

  const Vec3 pos = meas.eta.head<3>();
  if (path_.empty()) {
    path_.push_back(pos);
    path_.insert(path_.end(), waypoints_.begin(), waypoints_.end());
    last_heading_ = meas.eta(5);
  }
  const std::size_t n_seg = path_.size() - 1;

  Vec3 p0, p1;
  Eigen::Vector2d seg, d;
  double L = 0.0, along = 0.0;
  bool last = false;
  for (;;) {
    p0 = path_[segment_];
    p1 = path_[segment_ + 1];
    seg = p1.head<2>() - p0.head<2>();
    L = seg.norm();
    d = pos.head<2>() - p0.head<2>();
    along = d.dot(seg) / L;
    const double dist = (p1.head<2>() - pos.head<2>()).norm();
    last = segment_ == n_seg - 1;
    if (last) {
      if (dist < p_.finish_radius || along > L) {
        GuidanceOutput out;
        out.ref.depth = limited_depth(p1(2), dt);
        out.ref.heading = last_heading_;
        out.done = true;
        return out;
      }
      break;
    }
    if (dist < p_.accept || along > L) {
      ++segment_;
      continue;
    }
    break;
  }

  const double alpha = std::atan2(seg(1), seg(0));
  const double cross = -d(0) * std::sin(alpha) + d(1) * std::cos(alpha);
  const double psi_d = alpha + std::atan2(-cross, p_.lookahead);
  last_heading_ = psi_d;

  const double err = wrap(psi_d - meas.eta(5));
  double speed = p_.cruise * std::max(0.0, std::cos(err));
  if (last) {
    const double dist = (p1.head<2>() - pos.head<2>()).norm();
    speed = std::min(speed, 0.5 * dist + 0.05);
  }

  const double z_d = limited_depth(p0(2) + (p1(2) - p0(2)) * std::clamp(along / L, 0.0, 1.0), dt);

  GuidanceOutput out;
  out.ref = Reference{z_d, psi_d, speed, 0.0};
  return out;
}

}  // namespace auv
