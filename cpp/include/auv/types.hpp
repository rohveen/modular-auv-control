// Small vector and matrix types shared by the whole control core.
#pragma once

#include <Eigen/Dense>

namespace auv {

using Vec3 = Eigen::Matrix<double, 3, 1>;
using Vec6 = Eigen::Matrix<double, 6, 1>;
using Vec8 = Eigen::Matrix<double, 8, 1>;
using Mat3 = Eigen::Matrix<double, 3, 3>;
using Mat6x8 = Eigen::Matrix<double, 6, 8>;

constexpr double kPi = 3.14159265358979323846;
constexpr double deg2rad(double deg) { return deg * kPi / 180.0; }

}  // namespace auv
