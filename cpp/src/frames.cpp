#include "auv/frames.hpp"

#include <cmath>

namespace auv {

double wrap(double angle) {
  // Python's (a + pi) % (2 pi) - pi. C++ fmod keeps the sign of the dividend, so for a negative
  // remainder add one period; this is the same rule NumPy uses for floating-point "%".
  const double period = 2.0 * kPi;
  double m = std::fmod(angle + kPi, period);
  if (m < 0.0) m += period;
  return m - kPi;
}

Mat3 rot_zyx(double phi, double theta, double psi) {
  const double cphi = std::cos(phi), sphi = std::sin(phi);
  const double cth = std::cos(theta), sth = std::sin(theta);
  const double cpsi = std::cos(psi), spsi = std::sin(psi);
  Mat3 R;
  R << cpsi * cth, -spsi * cphi + cpsi * sth * sphi, spsi * sphi + cpsi * cphi * sth,
       spsi * cth, cpsi * cphi + sphi * sth * spsi, -cpsi * sphi + sth * spsi * cphi,
       -sth, cth * sphi, cth * cphi;
  return R;
}

Mat3 euler_rate_matrix(double phi, double theta) {
  const double cphi = std::cos(phi), sphi = std::sin(phi);
  const double cth = std::cos(theta), tth = std::tan(theta);
  Mat3 T;
  T << 1.0, sphi * tth, cphi * tth,
       0.0, cphi, -sphi,
       0.0, sphi / cth, cphi / cth;
  return T;
}

}  // namespace auv
