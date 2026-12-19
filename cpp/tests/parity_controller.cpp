// Parity for the controller: replay the inputs (measurement, reference, dt) that the Python
// simulator logged and compare the commanded force/torque with the logged Python output.
// The Python traces use heading_rate = None (see tools/make_parity_traces.py).
#include <gtest/gtest.h>

#include <algorithm>
#include <fstream>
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

void expect_replay_matches(const char* name) {
  const auv::Log log = auv::read_log(trace(name));
  ASSERT_GT(log.rows(), 1000);
  auv::VehicleController controller;  // fresh integrators, like the Python replay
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

}  // namespace

TEST(ControllerParity, StepScenario) { expect_replay_matches("step_nofilter.csv"); }
TEST(ControllerParity, WaypointMission) { expect_replay_matches("mission_nofilter.csv"); }

// Single steps from a fresh controller at random states: large roll and pitch, any yaw (so the
// angle wrapping is used), depth errors on both sides of the integration zone, all four references.
TEST(ControllerParity, RandomSingleSteps) {
  std::ifstream in(trace("controller_cases.csv"));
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
    auv::VehicleController controller;
    const auv::Vec6 tau = controller.update(meas, ref, v[0]);
    worst = std::max(worst, (tau - expected).cwiseAbs().maxCoeff());
    ++rows;
  }
  EXPECT_EQ(rows, 1000);
  EXPECT_LT(worst, 1e-9) << "largest tau difference from Python was " << worst;
}
