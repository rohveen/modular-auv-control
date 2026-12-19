#include <gtest/gtest.h>

#include <cmath>

#include "auv/frames.hpp"

using namespace auv;

TEST(Frames, WrapMapsToHalfOpenInterval) {
  EXPECT_NEAR(wrap(0.0), 0.0, 1e-15);
  EXPECT_NEAR(wrap(kPi), -kPi, 1e-15);        // [-pi, pi): +pi maps to -pi
  EXPECT_NEAR(wrap(-kPi), -kPi, 1e-15);
  EXPECT_NEAR(wrap(deg2rad(190.0)), deg2rad(-170.0), 1e-12);
  EXPECT_NEAR(wrap(deg2rad(-190.0)), deg2rad(170.0), 1e-12);
  EXPECT_NEAR(wrap(7.0 * kPi + 0.1), -kPi + 0.1, 1e-12);
  EXPECT_NEAR(wrap(-7.0 * kPi - 0.1), kPi - 0.1, 1e-12);
}

TEST(Frames, ZeroAnglesGiveIdentity) {
  EXPECT_LT((rot_zyx(0, 0, 0) - Mat3::Identity()).norm(), 1e-15);
  EXPECT_LT((euler_rate_matrix(0, 0) - Mat3::Identity()).norm(), 1e-15);
}

TEST(Frames, YawOf90DegreesTurnsForwardIntoEast) {
  // Heading 90 deg in NED: the body x axis points east (world y).
  const Vec3 world = rot_zyx(0, 0, deg2rad(90.0)) * Vec3(1, 0, 0);
  EXPECT_NEAR(world(0), 0.0, 1e-15);
  EXPECT_NEAR(world(1), 1.0, 1e-15);
  EXPECT_NEAR(world(2), 0.0, 1e-15);
}

TEST(Frames, RotationIsOrthonormalForArbitraryAngles) {
  const Mat3 R = rot_zyx(0.4, -0.7, 2.5);
  EXPECT_LT((R * R.transpose() - Mat3::Identity()).norm(), 1e-14);
  EXPECT_NEAR(R.determinant(), 1.0, 1e-14);
}

TEST(Frames, PitchingNoseUpPointsForwardAxisUpwards) {
  // Positive pitch raises the nose; in NED "up" is negative z.
  const Vec3 world = rot_zyx(0, deg2rad(30.0), 0) * Vec3(1, 0, 0);
  EXPECT_NEAR(world(2), -0.5, 1e-15);
}
