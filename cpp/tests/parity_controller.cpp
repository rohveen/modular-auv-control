// Parity for the controller: replay the inputs (measurement, reference, dt) that the Python
// simulator logged and compare the commanded force/torque with the logged Python output.
// Both configurations are checked: the default gains (heading filter on) and heading_rate = none.
#include <gtest/gtest.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <fstream>
#include <optional>
#include <sstream>
#include <string>
#include <vector>

#include "auv/controller.hpp"
#include "auv/log.hpp"
#include "trace_util.hpp"

namespace {

std::string sci(double x) {
  std::ostringstream o;
  o << std::scientific << x;
  return o.str();
}

void expect_replay_matches(const char* name, const auv::Gains& gains) {
  const auv::Log log = auv::read_log(trace(name));
  ASSERT_GT(log.rows(), 1000);
  auv::VehicleController controller(gains);  // fresh integrators, like the Python replay
  double worst = 0.0;
  for (Eigen::Index i = 0; i < log.rows(); ++i) {
    auv::Measurement meas;
    meas.t = log.at(i, auv::col::t);
    meas.eta = log.vec<6>(i, auv::col::meas_eta);
    meas.nu = log.vec<6>(i, auv::col::meas_nu);
    const auv::Reference ref{log.at(i, auv::col::ref_depth), log.at(i, auv::col::ref_heading),
                             log.at(i, auv::col::ref_surge), log.at(i, auv::col::ref_sway)};
    const auv::Vec6 tau = controller.update(meas, ref, log.at(i, auv::col::dt));
    worst = std::max(worst, (tau - log.vec<6>(i, auv::col::tau)).cwiseAbs().maxCoeff());
  }
  ::testing::Test::RecordProperty("max_abs_difference", sci(worst));
  EXPECT_LT(worst, 1e-9) << name << ": largest tau difference from Python was " << worst;
}

auv::Gains filter_off() {
  auv::Gains g;
  g.heading_rate = std::nullopt;
  return g;
}

void expect_cases_match(const char* name, const auv::Gains& gains) {
  std::ifstream in(trace(name));
  ASSERT_TRUE(in.is_open());
  std::string line;
  std::getline(in, line);  // comment line
  int rows = 0;
  double worst = 0.0;
  while (std::getline(in, line)) {
    std::stringstream ss(line);
    std::string cell;
    std::vector<double> v;
    while (std::getline(ss, cell, ',')) v.push_back(std::stod(cell));
    ASSERT_EQ(v.size(), 23u);  // dt, eta(6), nu(6), ref(4), tau(6)
    auv::Measurement meas;
    for (int i = 0; i < 6; ++i) {
      meas.eta(i) = v[1 + i];
      meas.nu(i) = v[7 + i];
    }
    const auv::Reference ref{v[13], v[14], v[15], v[16]};
    auv::Vec6 expected;
    for (int i = 0; i < 6; ++i) expected(i) = v[17 + i];
    auv::VehicleController controller(gains);
    const auv::Vec6 tau = controller.update(meas, ref, v[0]);
    worst = std::max(worst, (tau - expected).cwiseAbs().maxCoeff());
    ++rows;
  }
  EXPECT_EQ(rows, 1000);
  EXPECT_LT(worst, 1e-9) << name << ": largest tau difference from Python was " << worst;
}

// Sequences of steps (the integrator state is carried), one fresh controller per case.
void expect_sequences_match(const char* name, const auv::Gains& gains) {
  std::ifstream in(trace(name));
  ASSERT_TRUE(in.is_open());
  std::string line;
  std::getline(in, line);  // comment line
  int rows = 0;
  double worst = 0.0, largest_tau_pitch = 0.0;
  int current = -1;
  std::optional<auv::VehicleController> controller;
  while (std::getline(in, line)) {
    std::stringstream ss(line);
    std::string cell;
    std::vector<double> v;
    while (std::getline(ss, cell, ',')) v.push_back(std::stod(cell));
    ASSERT_EQ(v.size(), 24u);  // case, dt, eta(6), nu(6), ref(4), tau(6)
    if (static_cast<int>(v[0]) != current) {
      current = static_cast<int>(v[0]);
      controller.emplace(gains);
    }
    auv::Measurement meas;
    for (int i = 0; i < 6; ++i) {
      meas.eta(i) = v[2 + i];
      meas.nu(i) = v[8 + i];
    }
    const auv::Reference ref{v[14], v[15], v[16], v[17]};
    auv::Vec6 expected;
    for (int i = 0; i < 6; ++i) expected(i) = v[18 + i];
    const auv::Vec6 tau = controller->update(meas, ref, v[1]);
    worst = std::max(worst, (tau - expected).cwiseAbs().maxCoeff());
    largest_tau_pitch = std::max(largest_tau_pitch, std::abs(expected(4)));
    ++rows;
  }
  EXPECT_EQ(rows, 40 * 300);
  EXPECT_LT(worst, 1e-9) << name << ": largest tau difference from Python was " << worst;
}

}  // namespace

TEST(ControllerParity, StepScenarioWithHeadingFilter) { expect_replay_matches("step.csv", auv::Gains()); }
TEST(ControllerParity, WaypointMissionWithHeadingFilter) { expect_replay_matches("mission.csv", auv::Gains()); }
TEST(ControllerParity, StepScenarioWithoutFilter) { expect_replay_matches("step_nofilter.csv", filter_off()); }
TEST(ControllerParity, WaypointMissionWithoutFilter) { expect_replay_matches("mission_nofilter.csv", filter_off()); }

// Single steps from a fresh controller at random states: large roll and pitch, any yaw (so the
// angle wrapping is used), depth errors on both sides of the integration zone, all four references.
TEST(ControllerParity, RandomSingleStepsWithoutFilter) { expect_cases_match("controller_cases.csv", filter_off()); }
TEST(ControllerParity, RandomSingleStepsWithHeadingFilter) { expect_cases_match("controller_cases_filter.csv", auv::Gains()); }

// Munk feedforward with a 0.8 N m cap (the random velocities are large enough to reach the cap often).
TEST(ControllerParity, RandomSingleStepsWithMunkFeedforward) {
  auv::Gains g;
  g.munk_added = std::array<double, 3>{5.5, 12.7, 14.57};
  g.munk_limit = 0.8;
  expect_cases_match("controller_cases_munk.csv", g);
}

// Roll/pitch integral with a large ki: tilts inside and outside the 20 deg zone, clamp reached.
TEST(ControllerParity, AttitudeIntegralSequences) {
  auv::Gains g;
  g.attitude_ki = 6.0;
  expect_sequences_match("attitude_sequences.csv", g);
}
