// Parity: feed the generalized forces that the Python simulator logged into the C++ allocator and
// compare with the thrust commands Python computed from them.
#include <gtest/gtest.h>

#include <cstdlib>
#include <fstream>
#include <sstream>
#include <vector>
#include <string>

#include "auv/allocator.hpp"
#include "auv/log.hpp"
#include "trace_util.hpp"

namespace {

std::string sci(double x) {
  std::ostringstream o;
  o << std::scientific << x;
  return o.str();
}

void expect_allocator_matches(const char* name) {
  const auv::Log log = auv::read_log(trace(name));
  ASSERT_GT(log.rows(), 1000);
  const auv::Allocator alloc;
  double worst = 0.0;
  for (Eigen::Index i = 0; i < log.rows(); ++i) {
    const auv::Vec8 u = alloc.allocate(log.vec<6>(i, auv::col::tau));
    const auv::Vec8 expected = log.vec<8>(i, auv::col::u_cmd);
    worst = std::max(worst, (u - expected).cwiseAbs().maxCoeff());
  }
  ::testing::Test::RecordProperty("max_abs_difference_N", sci(worst));
  EXPECT_LT(worst, 1e-9) << name << ": largest difference from Python was " << worst << " N";
}

}  // namespace

// Random requests with random per-thruster effectiveness: failed (0), weak and strong thrusters, rank-losing pairs, saturation.
TEST(AllocatorParity, RandomRequestsWithFailedAndWeakThrusters) {
  std::ifstream in(trace("allocator_cases_faulty.csv"));
  ASSERT_TRUE(in.is_open());
  const auv::Allocator alloc;
  std::string line;
  std::getline(in, line);  // comment line
  int rows = 0, with_dead = 0;
  double worst = 0.0;
  while (std::getline(in, line)) {
    std::stringstream ss(line);
    std::string cell;
    std::vector<double> v;
    while (std::getline(ss, cell, ',')) v.push_back(std::stod(cell));
    ASSERT_EQ(v.size(), 22u);  // tau(6), effectiveness(8), u(8)
    auv::Vec6 tau;
    auv::Vec8 e, expected;
    for (int i = 0; i < 6; ++i) tau(i) = v[i];
    for (int i = 0; i < 8; ++i) {
      e(i) = v[6 + i];
      expected(i) = v[14 + i];
    }
    const auv::Vec8 u = alloc.allocate(tau, e);
    worst = std::max(worst, (u - expected).cwiseAbs().maxCoeff());
    for (int i = 0; i < 8; ++i) {
      if (e(i) == 0.0) {
        EXPECT_EQ(u(i), 0.0) << "a failed thruster must get no command";
        break;
      }
    }
    if ((e.array() == 0.0).any()) ++with_dead;
    ++rows;
  }
  EXPECT_EQ(rows, 2000);
  EXPECT_GT(with_dead, 1500);
  EXPECT_LT(worst, 1e-9) << "largest difference from Python was " << worst << " N";
}

TEST(AllocatorParity, StepScenario) { expect_allocator_matches("step.csv"); }
TEST(AllocatorParity, WaypointMission) { expect_allocator_matches("mission.csv"); }

// Random requests, many of them beyond the thruster limit, so the saturation scaling is compared
// against Python as well (the standard scenarios never saturate).
TEST(AllocatorParity, RandomRequestsIncludingSaturated) {
  std::ifstream in(trace("allocator_cases.csv"));
  ASSERT_TRUE(in.is_open());
  const auv::Allocator alloc;
  std::string line;
  std::getline(in, line);  // comment line
  int rows = 0, saturated = 0;
  double worst = 0.0;
  while (std::getline(in, line)) {
    std::stringstream ss(line);
    std::string cell;
    std::vector<double> v;
    while (std::getline(ss, cell, ',')) v.push_back(std::stod(cell));
    ASSERT_EQ(v.size(), 14u);
    auv::Vec6 tau;
    for (int i = 0; i < 6; ++i) tau(i) = v[i];
    auv::Vec8 expected;
    for (int i = 0; i < 8; ++i) expected(i) = v[6 + i];
    const auv::Vec8 u = alloc.allocate(tau);
    worst = std::max(worst, (u - expected).cwiseAbs().maxCoeff());
    if (expected.cwiseAbs().maxCoeff() > 40.0 - 1e-9) ++saturated;
    ++rows;
  }
  EXPECT_EQ(rows, 2000);
  EXPECT_GT(saturated, 300) << "the cases should exercise saturation";
  EXPECT_LT(worst, 1e-9) << "largest difference from Python was " << worst << " N";
}
