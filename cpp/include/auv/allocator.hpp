// Thruster allocation: generalized force/torque (6) -> per-thruster thrust (8).
// Mirrors auv/thrusters.py: minimum-norm solution, scaled down as a whole if any thruster saturates
// so the direction of the commanded force/torque is preserved.
#pragma once

#include <optional>

#include "auv/types.hpp"

namespace auv {

// Thruster order: H_FR, H_FL, H_RR, H_RL, V_FR, V_FL, V_RR, V_RL (same as auv.thrusters.NAMES).
Mat6x8 default_B();

class Allocator {
 public:
  explicit Allocator(const Mat6x8& B = default_B(), double max_thrust = 40.0);

  // Minimum-norm allocation u = pinv(B) * tau, then scaled so max |u_i| <= max_thrust.
  Vec8 allocate(const Vec6& tau) const;

  // With per-thruster effectiveness (0 = failed, else 0.05 to 2): u = pinv(B * diag(effectiveness)) * tau, then the same
  // scaling. Throws std::invalid_argument for an effectiveness outside those values.
  Vec8 allocate(const Vec6& tau, const std::optional<Vec8>& effectiveness) const;

  const Mat6x8& B() const { return B_; }
  double max_thrust() const { return max_thrust_; }

 private:
  Mat6x8 B_;
  Eigen::Matrix<double, 8, 6> B_pinv_;
  double max_thrust_;
};

}  // namespace auv
