#include <gtest/gtest.h>

#include <stdexcept>

#include "auv/controller.hpp"

using namespace auv;

namespace {
Measurement level_at_rest(double depth = 0.0, double yaw = 0.0) {
  Measurement m;
  m.eta << 0, 0, depth, 0, 0, yaw;
  m.nu.setZero();
  return m;
}
}  // namespace

TEST(Controller, NoErrorMeansNoForce) {
  VehicleController c;
  const Vec6 tau = c.update(level_at_rest(1.0), Reference{1.0, 0.0, 0.0, 0.0}, 0.01);
  EXPECT_EQ(tau.norm(), 0.0);
}

TEST(Controller, DepthErrorPushesDownWithProportionalPlusIntegralForce) {
  VehicleController c;
  // 0.1 m too shallow, inside the integration zone: one step of kp*e + ki*e*dt
  const Vec6 tau = c.update(level_at_rest(0.0), Reference{0.1, 0.0, 0.0, 0.0}, 0.01);
  EXPECT_NEAR(tau(2), 60.0 * 0.1 + 8.0 * 0.1 * 0.01, 1e-12);
  EXPECT_EQ(tau(0), 0.0);
  EXPECT_EQ(tau(1), 0.0);
}

TEST(Controller, DepthIntegratorIsClampedAtItsLimit) {
  VehicleController c;
  Vec6 tau;
  for (int i = 0; i < 20000; ++i) tau = c.update(level_at_rest(0.0), Reference{0.2, 0.0, 0.0, 0.0}, 0.01);
  EXPECT_NEAR(tau(2), 60.0 * 0.2 + 40.0, 1e-9);
}

TEST(Controller, DepthIntegratorDoesNotWindUpOutsideItsZone) {
  VehicleController c;
  Vec6 tau;
  for (int i = 0; i < 1000; ++i) tau = c.update(level_at_rest(0.0), Reference{2.0, 0.0, 0.0, 0.0}, 0.01);
  EXPECT_NEAR(tau(2), 60.0 * 2.0, 1e-12);  // proportional only: the integrator never started
}

TEST(Controller, ResetClearsTheIntegrators) {
  VehicleController c;
  for (int i = 0; i < 500; ++i) c.update(level_at_rest(0.0), Reference{0.2, 0.3, 0.4, 0.1}, 0.01);
  c.reset();
  const Vec6 after = c.update(level_at_rest(0.0), Reference{0.2, 0.3, 0.4, 0.1}, 0.01);
  VehicleController fresh;
  const Vec6 first = fresh.update(level_at_rest(0.0), Reference{0.2, 0.3, 0.4, 0.1}, 0.01);
  EXPECT_EQ((after - first).norm(), 0.0);
}

TEST(Controller, HeadingErrorTakesTheShortWayRound) {
  VehicleController c;
  // Pointing 170 deg, target -170 deg: the short way is +20 deg (positive yaw moment).
  const Vec6 tau = c.update(level_at_rest(0.0, deg2rad(170.0)), Reference{0.0, deg2rad(-170.0), 0, 0}, 0.01);
  EXPECT_GT(tau(5), 0.0);
  EXPECT_LT(tau(5), 4.0 * deg2rad(21.0));
}

TEST(Controller, SpeedIntegratorIsClamped) {
  VehicleController c;
  Vec6 tau;
  for (int i = 0; i < 20000; ++i) tau = c.update(level_at_rest(), Reference{0.0, 0.0, 1.0, 0.0}, 0.01);
  EXPECT_NEAR(tau(0), 40.0 * 1.0 + 20.0, 1e-9);
}

TEST(Controller, LevelingOpposesRollAndPitch) {
  VehicleController c;
  Measurement m = level_at_rest();
  m.eta(3) = 0.2;   // rolled
  m.eta(4) = -0.1;  // pitched
  const Vec6 tau = c.update(m, Reference{0.0, 0.0, 0.0, 0.0}, 0.01);
  EXPECT_LT(tau(3), 0.0);
  EXPECT_GT(tau(4), 0.0);
}

TEST(Controller, AttitudeIntegralPushesAgainstASteadyTilt) {
  Gains g;
  g.attitude_ki = 2.0;
  VehicleController c(g);
  Measurement m = level_at_rest();
  m.eta(4) = 0.1;  // pitched up 0.1 rad, held
  Vec6 first = c.update(m, Reference{0.0, 0.0, 0.0, 0.0}, 0.01);
  EXPECT_NEAR(first(4), -g.attitude.kp * 0.1 - 2.0 * 0.1 * 0.01, 1e-12);
  Vec6 tau = first;
  for (int i = 0; i < 100; ++i) tau = c.update(m, Reference{0.0, 0.0, 0.0, 0.0}, 0.01);
  EXPECT_NEAR(tau(4), -g.attitude.kp * 0.1 - 2.0 * 0.1 * 0.01 * 101, 1e-9);
  EXPECT_EQ(tau(3), 0.0);  // roll is level, so its integrator stays at zero
}

TEST(Controller, AttitudeIntegralIsClampedAndOnlyActsInsideItsZone) {
  Gains g;
  g.attitude_ki = 50.0;
  Measurement m = level_at_rest();
  m.eta(3) = 0.3;  // 17 deg, inside the 20 deg zone
  VehicleController c(g);
  Vec6 tau;
  for (int i = 0; i < 2000; ++i) tau = c.update(m, Reference{0.0, 0.0, 0.0, 0.0}, 0.01);
  EXPECT_NEAR(tau(3), -g.attitude.kp * 0.3 - g.i_limit.attitude, 1e-9);  // clamp reached
  m.eta(3) = -0.5;  // 29 deg, outside the zone: no integration, so no winding
  VehicleController outside(g);
  for (int i = 0; i < 2000; ++i) tau = outside.update(m, Reference{0.0, 0.0, 0.0, 0.0}, 0.01);
  EXPECT_NEAR(tau(3), g.attitude.kp * 0.5, 1e-12);
}

TEST(Controller, ResetClearsTheAttitudeIntegrators) {
  Gains g;
  g.attitude_ki = 5.0;
  VehicleController c(g);
  Measurement m = level_at_rest();
  m.eta(3) = 0.1;
  m.eta(4) = -0.1;
  for (int i = 0; i < 200; ++i) c.update(m, Reference{0.0, 0.0, 0.0, 0.0}, 0.01);
  c.reset();
  const Vec6 tau = c.update(level_at_rest(), Reference{0.0, 0.0, 0.0, 0.0}, 0.01);
  EXPECT_EQ(tau.norm(), 0.0);
}

namespace {
Measurement moving(double u, double v, double w) {
  Measurement m = level_at_rest(2.0);
  m.nu << u, v, w, 0, 0, 0;
  return m;
}
}  // namespace

TEST(Controller, MunkFeedforwardIsOffByDefaultAndFollowsTheFormulaWhenOn) {
  const Reference ref{2.0, 0.0, 0.5, 0.1};
  const Vec6 off = VehicleController().update(moving(0.5, 0.1, 0.15), ref, 0.02);
  EXPECT_EQ(off(3), 0.0);
  EXPECT_EQ(off(4), 0.0);
  Gains g;
  g.munk_added = std::array<double, 3>{5.5, 12.7, 14.57};
  const Vec6 on = VehicleController(g).update(moving(0.5, 0.1, 0.15), ref, 0.02);
  EXPECT_NEAR(on(3), 0.1 * 0.15 * (14.57 - 12.7), 1e-12);
  EXPECT_NEAR(on(4), 0.5 * 0.15 * (5.5 - 14.57), 1e-12);
  EXPECT_EQ(on(0), off(0));
  EXPECT_EQ(on(5), off(5));
}

TEST(Controller, MunkFeedforwardIsClamped) {
  Gains g;
  g.munk_added = std::array<double, 3>{5.5, 12.7, 14.57};
  g.munk_limit = 0.3;
  const Vec6 tau = VehicleController(g).update(moving(1.0, 0.0, 1.0), Reference{2.0, 0.0, 1.0, 0.0}, 0.02);
  EXPECT_EQ(tau(4), -0.3);
}

TEST(Controller, TheDefaultGainsEnableThe50DegPerSecondHeadingFilter) {
  VehicleController c;
  // 90 deg turn requested from a standing start: the filtered reference moves only 0.5 deg in
  // the first 0.01 s, so the yaw moment is kp * 0.5 deg (plus a tiny integral term), not kp * 90 deg.
  Measurement m = level_at_rest();
  const Vec6 tau = c.update(m, Reference{0.0, deg2rad(90.0), 0.0, 0.0}, 0.01);
  EXPECT_NEAR(tau(5), 4.0 * deg2rad(0.5) + 0.8 * deg2rad(0.5) * 0.01, 1e-12);
}

TEST(Controller, WithoutTheFilterTheWholeErrorIsSeenAtOnce) {
  Gains g;
  g.heading_rate = std::nullopt;
  VehicleController c(g);
  const Vec6 tau = c.update(level_at_rest(), Reference{0.0, deg2rad(90.0), 0.0, 0.0}, 0.01);
  EXPECT_NEAR(tau(5), 4.0 * deg2rad(90.0), 1e-12);  // outside the integration zone: P only
}
