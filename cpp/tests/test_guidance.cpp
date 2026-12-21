#include <gtest/gtest.h>

#include <cmath>
#include <stdexcept>

#include "auv/guidance.hpp"

using namespace auv;

namespace {
Measurement at(double t, double x, double y, double z, double yaw = 0.0) {
  Measurement m;
  m.t = t;
  m.eta << x, y, z, 0, 0, yaw;
  m.nu.setZero();
  return m;
}
}  // namespace

TEST(Guidance, RejectsAnEmptyMissionAndANegativeDepthRate) {
  EXPECT_THROW(LOSGuidance(std::vector<Vec3>{}), std::invalid_argument);
  GuidanceParams p;
  p.max_depth_rate = -0.1;
  EXPECT_THROW(LOSGuidance({Vec3(1, 0, 0)}, p), std::invalid_argument);
}

TEST(Guidance, StraightLegStartsAtCruiseSpeedHeadingAlongTheLegAtTheStartDepth) {
  LOSGuidance g({Vec3(10, 0, 2.0)});
  const GuidanceOutput o = g.update(at(0.0, 0, 0, 0.5));
  EXPECT_FALSE(o.done);
  EXPECT_NEAR(o.ref.heading, 0.0, 1e-15);
  EXPECT_NEAR(o.ref.surge, 0.5, 1e-15);
  EXPECT_EQ(o.ref.sway, 0.0);
  EXPECT_NEAR(o.ref.depth, 0.5, 1e-15);  // first call: no time has passed, no depth change yet
  ASSERT_EQ(g.path().size(), 2u);        // start point + one waypoint
}

TEST(Guidance, DepthReferenceFollowsTheLegButNoFasterThanTheRateLimit) {
  LOSGuidance g({Vec3(10, 0, 2.0)});
  g.update(at(0.0, 0, 0, 0.5));
  // Halfway along the leg the straight-line depth is 1.25 m, but 0.5 m/s * 1 s allows only 0.5 m.
  EXPECT_NEAR(g.update(at(1.0, 5, 0, 0.5)).ref.depth, 1.0, 1e-12);
  EXPECT_NEAR(g.update(at(2.0, 5, 0, 1.0)).ref.depth, 1.25, 1e-12);  // now within reach
}

TEST(Guidance, TheRateLimitUsesTheRealTimestepAndNeverMovesBackwardsInTime) {
  LOSGuidance g({Vec3(10, 0, 3.0)});
  g.update(at(0.0, 0, 0, 0.0));
  // 0.2 s at 0.5 m/s: 0.1 m, although the target (1.5 m at halfway) is far away
  EXPECT_NEAR(g.update(at(0.2, 5, 0, 0.0)).ref.depth, 0.1, 1e-12);
  // the same timestamp again, and a timestamp in the past: dt is 0, so the reference holds
  EXPECT_NEAR(g.update(at(0.2, 5, 0, 0.0)).ref.depth, 0.1, 1e-12);
  EXPECT_NEAR(g.update(at(0.1, 5, 0, 0.0)).ref.depth, 0.1, 1e-12);
}

TEST(Guidance, SteersBackTowardTheLegWithTheLookaheadAngle) {
  LOSGuidance g({Vec3(10, 0, 0.0)});
  g.update(at(0.0, 0, 0, 0.0));
  // 2 m to the right of the leg (east of a north-going... here: +y of an x-axis leg), lookahead 2 m
  const GuidanceOutput o = g.update(at(0.1, 5, 2, 0.0));
  EXPECT_NEAR(o.ref.heading, -kPi / 4.0, 1e-12);
  EXPECT_NEAR(o.ref.surge, 0.5 * std::cos(kPi / 4.0), 1e-12);  // slowed down by the heading error
}

TEST(Guidance, SwitchesToTheNextLegNearTheWaypointAndTurnsToIt) {
  LOSGuidance g({Vec3(5, 0, 1.0), Vec3(5, 5, 1.0)});
  g.update(at(0.0, 0, 0, 1.0));
  EXPECT_EQ(g.segment(), 0u);
  const GuidanceOutput o = g.update(at(0.1, 4.5, 0, 1.0));  // 0.5 m from the corner, accept is 1 m
  EXPECT_EQ(g.segment(), 1u);
  // second leg points along +y: alpha = pi/2; the vehicle is 0.5 m to its side
  EXPECT_NEAR(o.ref.heading, kPi / 2.0 + std::atan2(-0.5, 2.0), 1e-12);
}

TEST(Guidance, ASegmentPassedWithoutGettingCloseIsAlsoLeft) {
  LOSGuidance g({Vec3(5, 0, 1.0), Vec3(5, 5, 1.0)});
  g.update(at(0.0, 0, 0, 1.0));
  g.update(at(0.1, 6.5, 3.0, 1.0));  // beyond the end of leg 0 and more than 1 m from its end
  EXPECT_EQ(g.segment(), 1u);
}

TEST(Guidance, FinishesNearTheLastWaypointHoldingTheLastHeadingAndFinalDepth) {
  LOSGuidance g({Vec3(10, 0, 2.0)});
  g.update(at(0.0, 0, 0, 0.5));
  const double heading = g.update(at(0.1, 5, 1, 0.5)).ref.heading;
  const GuidanceOutput o = g.update(at(0.2, 9.7, 0, 0.5, 1.0));
  EXPECT_TRUE(o.done);
  EXPECT_EQ(o.ref.heading, heading);  // the last heading is held, not recomputed
  EXPECT_NEAR(o.ref.depth, 0.5 + 2 * 0.5 * 0.1, 1e-12);  // moved 0.05 m on each of the two later calls: still rate limited on the way out
  EXPECT_EQ(o.ref.surge, 0.0);
}

TEST(Guidance, SlowsDownApproachingTheLastWaypoint) {
  LOSGuidance g({Vec3(10, 0, 0.0)});
  g.update(at(0.0, 0, 0, 0.0));
  const GuidanceOutput o = g.update(at(0.1, 9.0, 0, 0.0));  // 1 m to go: 0.5 * 1 + 0.05 = 0.55 > 0.5
  EXPECT_NEAR(o.ref.surge, 0.5, 1e-12);
  const GuidanceOutput o2 = g.update(at(0.2, 9.4, 0, 0.0));  // 0.6 m to go: 0.5*0.6+0.05 = 0.35
  EXPECT_NEAR(o2.ref.surge, 0.35, 1e-12);
}

TEST(Guidance, AMissionStartedAtItsEndIsDoneAtOnceAndHoldsTheStartingHeading) {
  LOSGuidance g({Vec3(0.3, 0, 2.0)});
  const GuidanceOutput o = g.update(at(0.0, 0, 0, 0.5, 1.2));
  EXPECT_TRUE(o.done);
  EXPECT_EQ(o.ref.heading, 1.2);
  EXPECT_NEAR(o.ref.depth, 2.0, 1e-15);  // the limiter starts at its target, as in Python
}
