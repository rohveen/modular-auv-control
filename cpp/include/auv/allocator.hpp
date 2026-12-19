// Thruster allocation: generalized force/torque (6) -> per-thruster thrust (8).
// Mirrors auv/thrusters.py: minimum-norm solution, scaled down as a whole if any thruster saturates
// so the direction of the commanded force/torque is preserved.
#pragma once

#include <Eigen/Dense>

namespace auv {

using Vec6 = Eigen::Matrix<double, 6, 1>;
using Vec8 = Eigen::Matrix<double, 8, 1>;
using Mat6x8 = Eigen::Matrix<double, 6, 8>;

// Thruster order: H_FR, H_FL, H_RR, H_RL, V_FR, V_FL, V_RR, V_RL (same as auv.thrusters.NAMES).
Mat6x8 default_B();

class Allocator {
 public:
  explicit Allocator(const Mat6x8& B = default_B(), double max_thrust = 40.0);

  // Minimum-norm allocation u = pinv(B) * tau, then scaled so max |u_i| <= max_thrust.
  Vec8 allocate(const Vec6& tau) const;

  const Mat6x8& B() const { return B_; }
  double max_thrust() const { return max_thrust_; }

 private:
  Mat6x8 B_;
  Eigen::Matrix<double, 8, 6> B_pinv_;
  double max_thrust_;
};

}  // namespace auv
