#include "auv/controller.hpp"

#include <algorithm>
#include <cmath>

#include "auv/frames.hpp"

namespace auv {

namespace {
double clamp(double x, double lim) { return std::clamp(x, -lim, lim); }
}  // namespace

VehicleController::VehicleController(const Gains& gains) : g_(gains) {
  if (g_.heading_rate) heading_filter_.emplace(*g_.heading_rate);
  reset();
}

void VehicleController::reset() {
  i_depth_ = i_head_ = i_surge_ = i_sway_ = 0.0;
  i_roll_ = i_pitch_ = 0.0;
  if (heading_filter_) heading_filter_->reset();
}

Vec6 VehicleController::update(const Measurement& meas, const Reference& ref, double dt) {
  const auto& lim = g_.i_limit;
  const double phi = meas.eta(3), theta = meas.eta(4), psi = meas.eta(5);
  const Mat3 R = rot_zyx(phi, theta, psi);
  const double z_dot = (R * meas.nu.head<3>())(2);
  const double psi_dot = (euler_rate_matrix(phi, theta) * meas.nu.tail<3>())(2);

  // depth (world z) -> force along world z
  const double e_z = ref.depth - meas.eta(2);
  if (std::abs(e_z) < g_.i_zone.depth) {  // conditional integration: no windup on big steps
    i_depth_ = clamp(i_depth_ + g_.depth.ki * e_z * dt, lim.depth);
  }
  const double f_z = g_.depth.kp * e_z + i_depth_ - g_.depth.kd * z_dot;

  // heading -> yaw moment (the filtered reference reduces overshoot on large steps)
  const double psi_d = heading_filter_ ? heading_filter_->update(ref.heading, psi, dt) : ref.heading;
  const double e_psi = wrap(psi_d - psi);
  if (std::abs(e_psi) < g_.i_zone.heading) {
    i_head_ = clamp(i_head_ + g_.heading.ki * e_psi * dt, lim.heading);
  }
  const double n = g_.heading.kp * e_psi + i_head_ - g_.heading.kd * psi_dot;

  // roll / pitch leveling (PID; with attitude_ki = 0 this is the PD loop). Conditional integration,
  // like depth and heading: no windup while the vehicle is far from level, and a clamp.
  if (std::abs(phi) < g_.i_zone.attitude) {
    i_roll_ = clamp(i_roll_ - g_.attitude_ki * phi * dt, lim.attitude);
  }
  if (std::abs(theta) < g_.i_zone.attitude) {
    i_pitch_ = clamp(i_pitch_ - g_.attitude_ki * theta * dt, lim.attitude);
  }
  double k = -g_.attitude.kp * phi + i_roll_ - g_.attitude.kd * meas.nu(3);
  double m = -g_.attitude.kp * theta + i_pitch_ - g_.attitude.kd * meas.nu(4);
  if (g_.munk_added) {
    // Munk moment (v x M v) with the measured body velocity, cancelled: roll v*w*(Za-Ya), pitch u*w*(Xa-Za)
    const double u = meas.nu(0), v = meas.nu(1), w = meas.nu(2);
    const auto& a = *g_.munk_added;
    k = k + clamp(v * w * (a[2] - a[1]), g_.munk_limit);
    m = m + clamp(u * w * (a[0] - a[2]), g_.munk_limit);
  }

  // body-frame speed loops (PI)
  const double e_u = ref.surge - meas.nu(0);
  const double e_v = ref.sway - meas.nu(1);
  i_surge_ = clamp(i_surge_ + g_.surge.ki * e_u * dt, lim.speed);
  i_sway_ = clamp(i_sway_ + g_.sway.ki * e_v * dt, lim.speed);
  const double f_x = g_.surge.kp * e_u + i_surge_;
  const double f_y = g_.sway.kp * e_v + i_sway_;

  const Vec3 force = Vec3(f_x, f_y, 0.0) + R.transpose() * Vec3(0.0, 0.0, f_z);
  Vec6 tau;
  tau << force, k, m, n;
  return tau;
}

}  // namespace auv
