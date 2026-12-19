// Frame transforms. Mirrors auv/frames.py (NED world frame, z down; body frame x fwd, y right, z down).
#pragma once

#include "auv/types.hpp"

namespace auv {

// Wrap an angle in radians to [-pi, pi).
double wrap(double angle);

// Rotation matrix body -> world for ZYX Euler angles (roll phi, pitch theta, yaw psi).
Mat3 rot_zyx(double phi, double theta, double psi);

// Maps body angular rates (p, q, r) to Euler angle rates. Singular at theta = +/-90 deg.
Mat3 euler_rate_matrix(double phi, double theta);

}  // namespace auv
