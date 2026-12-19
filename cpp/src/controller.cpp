#include "auv/controller.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

#include "auv/frames.hpp"

namespace auv {

namespace {
double clamp(double x, double lim) { return std::clamp(x, -lim, lim); }
}  // namespace

VehicleController::VehicleController(const Gains& gains) : g_(gains) {
  if (g_.heading_rate.has_value()) {
    throw std::invalid_argument(
        "Gains::heading_rate is set, but the heading reference filter is not part of the C++ "
        "controller yet (step 2c-2). Leave it as std::nullopt.");
  }
  reset();
}

void VehicleController::reset() { i_depth_ = i_head_ = i_surge_ = i_sway_ = 0.0; }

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

  // heading -> yaw moment
  const double psi_d = ref.heading;
  const double e_psi = wrap(psi_d - psi);
  if (std::abs(e_psi) < g_.i_zone.heading) {
    i_head_ = clamp(i_head_ + g_.heading.ki * e_psi * dt, lim.heading);
  }
  const double n = g_.heading.kp * e_psi + i_head_ - g_.heading.kd * psi_dot;

  // roll / pitch leveling (PD)
  const double k = -g_.attitude.kp * phi - g_.attitude.kd * meas.nu(3);
  const double m = -g_.attitude.kp * theta - g_.attitude.kd * meas.nu(4);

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
