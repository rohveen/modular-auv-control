#include <gtest/gtest.h>

#include <algorithm>

#include "auv/heading_filter.hpp"
#include "auv/types.hpp"

using auv::deg2rad;
using auv::HeadingRefFilter;
constexpr double rad2deg(double r) { return r * 180.0 / auv::kPi; }

TEST(HeadingFilter, StartsFromTheMeasuredHeading) {
  HeadingRefFilter f(deg2rad(50.0));
  EXPECT_NEAR(rad2deg(f.update(deg2rad(30.0), deg2rad(30.0), 0.1)), 30.0, 1e-9);
}

TEST(HeadingFilter, RampsAtTheRateLimitIgnoresLaterMeasurementsAndStopsAtTheTarget) {
  HeadingRefFilter f(deg2rad(50.0));
  for (int i = 1; i <= 12; ++i) {
    const double got = rad2deg(f.update(deg2rad(60.0), i == 1 ? 0.0 : 99.0, 0.1));
    EXPECT_NEAR(got, std::min(5.0 * i, 60.0), 1e-9) << "step " << i;
  }
  EXPECT_NEAR(rad2deg(f.update(deg2rad(60.0), 0.0, 0.1)), 60.0, 1e-9);
}

TEST(HeadingFilter, TakesTheShortWayAcrossTheSeam) {
  HeadingRefFilter f(deg2rad(50.0));
  const double expected[] = {175.0, -180.0, -175.0, -170.0, -170.0};
  for (int i = 0; i < 5; ++i) {
    const double got = rad2deg(f.update(deg2rad(-170.0), i == 0 ? deg2rad(170.0) : 0.0, 0.1));
    EXPECT_NEAR(got, expected[i], 1e-9) << "step " << i;
  }
}

TEST(HeadingFilter, NegativeStepsGoTheOtherWay) {
  HeadingRefFilter f(deg2rad(50.0));
  EXPECT_NEAR(rad2deg(f.update(deg2rad(-40.0), 0.0, 0.2)), -10.0, 1e-9);
  EXPECT_NEAR(rad2deg(f.update(deg2rad(-40.0), 0.0, 0.2)), -20.0, 1e-9);
}

TEST(HeadingFilter, ResetStartsFromTheMeasuredHeadingAgain) {
  HeadingRefFilter f(deg2rad(50.0));
  f.update(deg2rad(90.0), 0.0, 0.1);
  f.reset();
  EXPECT_NEAR(rad2deg(f.update(deg2rad(90.0), deg2rad(80.0), 0.1)), 85.0, 1e-9);
}

TEST(HeadingFilter, ZeroTimeStepMeansNoMovement) {
  HeadingRefFilter f(deg2rad(50.0));
  f.update(deg2rad(90.0), 0.0, 0.1);
  EXPECT_NEAR(rad2deg(f.update(deg2rad(90.0), 0.0, 0.0)), 5.0, 1e-9);
}
