// Rate limiter on the heading reference: moves the filtered heading toward the target at no more
// than max_rate [rad/s]. Mirrors HeadingRefFilter in auv/controller.py.
//
// Keeps the heading error seen by the PID small during a large turn, which stops the integrator
// winding up and the derivative term kicking at the start of the step. The filter starts from the
// *measured* heading on the first update after construction or reset(), so a vehicle that already
// points where it is told to point sees no reference motion.
#pragma once

#include <optional>

namespace auv {

class HeadingRefFilter {
 public:
  explicit HeadingRefFilter(double max_rate);

  void reset();

  // psi_target, psi_meas in rad; dt in s. Returns the filtered reference in [-pi, pi).
  double update(double psi_target, double psi_meas, double dt);

 private:
  double max_rate_;                // rad/s
  std::optional<double> psi_f_;    // filtered reference; empty until the first update
};

}  // namespace auv
