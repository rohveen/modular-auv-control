#include <gtest/gtest.h>

#include <cmath>
#include <limits>
#include <stdexcept>

#include "auv/allocator.hpp"

using auv::Allocator;
using auv::Mat6x8;
using auv::Vec6;
using auv::Vec8;

namespace {
Vec8 ones() { return Vec8::Ones(); }
}  // namespace

TEST(Allocator, EffectivenessOfOneEverywhereGivesTheSameAnswerAsNone) {
  const Allocator alloc;
  Vec6 tau;
  tau << 5, -3, 8, 0.4, -0.2, 0.7;
  EXPECT_LT((alloc.allocate(tau, ones()) - alloc.allocate(tau)).cwiseAbs().maxCoeff(), 1e-12);
  EXPECT_EQ(alloc.allocate(tau, std::nullopt), alloc.allocate(tau));
}

TEST(Allocator, AFailedThrusterGetsNoCommandAndTheOthersStillDeliverTheRequest) {
  const Allocator alloc;
  Vec6 tau;
  tau << 6, -4, 9, 0.5, -0.3, 0.8;
  for (int dead = 0; dead < 8; ++dead) {
    Vec8 e = ones();
    e(dead) = 0.0;
    const Vec8 u = alloc.allocate(tau, e);
    EXPECT_EQ(u(dead), 0.0) << "thruster " << dead;
    EXPECT_LT((alloc.B() * e.cwiseProduct(u) - tau).cwiseAbs().maxCoeff(), 1e-9) << "thruster " << dead;
  }
}

TEST(Allocator, AWeakThrusterIsAskedForProportionallyMore) {
  const Allocator alloc;
  Vec6 tau;
  tau << 6, -4, 9, 0.5, -0.3, 0.8;
  Vec8 e = ones();
  e(4) = 0.5;
  const Vec8 u = alloc.allocate(tau, e);
  EXPECT_LT((alloc.B() * e.cwiseProduct(u) - tau).cwiseAbs().maxCoeff(), 1e-9);
}

TEST(Allocator, SaturationStillPreservesTheDirectionWithAFailedThruster) {
  const Allocator alloc;
  Vec6 tau;
  tau << 400, -300, 500, 5, -3, 8;
  Vec8 e = ones();
  e(2) = 0.0;
  const Vec8 u = alloc.allocate(tau, e);
  EXPECT_NEAR(u.cwiseAbs().maxCoeff(), alloc.max_thrust(), 1e-9);
  const Vec6 delivered = alloc.B() * e.cwiseProduct(u);
  EXPECT_NEAR(delivered.normalized().dot(tau.normalized()), 1.0, 1e-9);
}

TEST(Allocator, RejectsEffectivenessThatIsNeitherZeroNorInRange) {
  const Allocator alloc;
  Vec6 tau = Vec6::Zero();
  for (double bad : {-0.1, 0.01, 2.5, std::nan(""), std::numeric_limits<double>::infinity()}) {
    Vec8 e = ones();
    e(3) = bad;
    EXPECT_THROW(alloc.allocate(tau, e), std::invalid_argument) << bad;
  }
}

TEST(Allocator, EveryColumnStartsWithAUnitForceDirection) {
  const Mat6x8 B = auv::default_B();
  for (int j = 0; j < 8; ++j) {
    EXPECT_NEAR(B.col(j).head<3>().norm(), 1.0, 1e-15) << "thruster " << j;
  }
}

TEST(Allocator, ZeroRequestGivesZeroThrust) {
  const Vec8 u = Allocator().allocate(Vec6::Zero());
  EXPECT_EQ(u.norm(), 0.0);
}

TEST(Allocator, PureHeaveIsSharedEquallyByTheFourVerticalThrusters) {
  Vec6 tau = Vec6::Zero();
  tau(2) = 40.0;  // 40 N down
  const Vec8 u = Allocator().allocate(tau);
  for (int j = 0; j < 4; ++j) EXPECT_NEAR(u(j), 0.0, 1e-12) << "horizontal " << j;
  for (int j = 4; j < 8; ++j) EXPECT_NEAR(u(j), 10.0, 1e-12) << "vertical " << j;
}

TEST(Allocator, ReproducesAFeasibleRequestExactly) {
  const Allocator alloc;
  Vec6 tau;
  tau << 12.0, -7.0, 20.0, 0.8, -0.5, 1.2;
  const Vec8 u = alloc.allocate(tau);
  EXPECT_LT(u.cwiseAbs().maxCoeff(), alloc.max_thrust());
  EXPECT_LT((alloc.B() * u - tau).norm(), 1e-12);
}

TEST(Allocator, SaturationScalesAllThrustersTogetherAndKeepsTheDirection) {
  Vec6 tau;
  tau << 400.0, 100.0, -300.0, 5.0, -4.0, 8.0;
  const Allocator limited;                                   // 40 N limit
  const Allocator unlimited(auv::default_B(), 1e12);         // same geometry, no limit
  const Vec8 u = limited.allocate(tau);
  const Vec8 u0 = unlimited.allocate(tau);
  EXPECT_NEAR(u.cwiseAbs().maxCoeff(), 40.0, 1e-12);          // the limit is reached, not exceeded
  const double scale = 40.0 / u0.cwiseAbs().maxCoeff();
  EXPECT_LT((u - scale * u0).norm(), 1e-12);                  // one common factor for every thruster
  EXPECT_LT(scale, 1.0);
}
