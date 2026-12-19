#include "auv/allocator.hpp"

#include <cmath>

namespace auv {
namespace {

// One column of B: the unit force direction and its moment about the centre of gravity.
Vec6 column(const Eigen::Vector3d& pos, const Eigen::Vector3d& direction) {
  const Eigen::Vector3d d = direction.normalized();
  Vec6 c;
  c.head<3>() = d;
  c.tail<3>() = pos.cross(d);
  return c;
}

}  // namespace

Mat6x8 default_B() {
  using V = Eigen::Vector3d;
  Mat6x8 B;
  B.col(0) = column(V(0.14, 0.10, 0.0), V(1, -1, 0));    // H_FR
  B.col(1) = column(V(0.14, -0.10, 0.0), V(1, 1, 0));    // H_FL
  B.col(2) = column(V(-0.14, 0.10, 0.0), V(1, 1, 0));    // H_RR
  B.col(3) = column(V(-0.14, -0.10, 0.0), V(1, -1, 0));  // H_RL
  B.col(4) = column(V(0.12, 0.22, 0.0), V(0, 0, 1));     // V_FR
  B.col(5) = column(V(0.12, -0.22, 0.0), V(0, 0, 1));    // V_FL
  B.col(6) = column(V(-0.12, 0.22, 0.0), V(0, 0, 1));    // V_RR
  B.col(7) = column(V(-0.12, -0.22, 0.0), V(0, 0, 1));   // V_RL
  return B;
}

Allocator::Allocator(const Mat6x8& B, double max_thrust) : B_(B), max_thrust_(max_thrust) {
  B_pinv_ = B_.completeOrthogonalDecomposition().pseudoInverse();
}

Vec8 Allocator::allocate(const Vec6& tau) const {
  Vec8 u = B_pinv_ * tau;
  const double peak = u.cwiseAbs().maxCoeff();
  if (peak > max_thrust_) {
    u *= max_thrust_ / peak;
  }
  return u;
}

}  // namespace auv
