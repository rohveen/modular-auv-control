// Parity for the guidance. Guidance has memory (the segment it is on, the previous depth
// reference, the previous timestamp), so it is compared over whole sequences:
//  * the Python mission logs: replay each logged measurement, compare the reference;
//  * synthetic sequences with random waypoints, skipped segments, timestamp gaps and repeated
//    timestamps (guidance_cases.csv), which the standard mission never produces; the last 20 have a
//    leg that only changes depth (same x-y as the point before it).
#include <gtest/gtest.h>

#include <algorithm>
#include <fstream>
#include <map>
#include <sstream>
#include <string>
#include <vector>

#include "auv/guidance.hpp"
#include "auv/log.hpp"
#include "trace_util.hpp"

namespace {

std::vector<auv::Vec3> mission_waypoints() {
  return {auv::Vec3(8, 0, 2.0), auv::Vec3(8, 8, 2.0), auv::Vec3(0, 8, 3.0), auv::Vec3(0, 0, 3.0)};
}

// Compare the four reference fields; returns the largest absolute difference.
double ref_difference(const auv::Reference& a, double depth, double heading, double surge, double sway) {
  return std::max({std::abs(a.depth - depth), std::abs(a.heading - heading),
                   std::abs(a.surge - surge), std::abs(a.sway - sway)});
}

void expect_mission_replay(const char* name) {
  const auv::Log log = auv::read_log(trace(name));
  ASSERT_GT(log.rows(), 1000);
  auv::LOSGuidance guidance(mission_waypoints());
  double worst = 0.0;
  for (Eigen::Index i = 0; i < log.rows(); ++i) {
    auv::Measurement meas;
    meas.t = log.at(i, auv::col::t);
    meas.eta = log.vec<6>(i, auv::col::meas_eta);
    meas.nu = log.vec<6>(i, auv::col::meas_nu);
    const auv::GuidanceOutput out = guidance.update(meas);
    worst = std::max(worst, ref_difference(out.ref, log.at(i, auv::col::ref_depth),
                                           log.at(i, auv::col::ref_heading),
                                           log.at(i, auv::col::ref_surge),
                                           log.at(i, auv::col::ref_sway)));
    // The simulator stops at the first `done`, so only the last logged row may be done.
    EXPECT_EQ(out.done, i == log.rows() - 1) << "row " << i;
  }
  EXPECT_LT(worst, 1e-9) << name << ": largest reference difference from Python was " << worst;
}

struct Step {
  double t;
  auv::Vec6 eta;
  double depth, heading, surge, sway;
  bool done;
};

struct Case {
  std::vector<auv::Vec3> waypoints;
  std::vector<Step> steps;
};

}  // namespace

TEST(GuidanceParity, MissionWithCurrent) { expect_mission_replay("mission.csv"); }
TEST(GuidanceParity, MissionInStillWater) { expect_mission_replay("mission_still.csv"); }

TEST(GuidanceParity, RandomMissionsWithSkippedSegmentsOddTimestampsAndDiveLegs) {
  std::ifstream in(trace("guidance_cases.csv"));
  ASSERT_TRUE(in.is_open());
  // "W,case,x,y,z" is a waypoint; "S,case,t,x,y,z,roll,pitch,yaw,depth,heading,surge,sway,done" a step.
  std::map<int, Case> cases;
  std::string line;
  while (std::getline(in, line)) {
    if (line.empty() || line[0] == '#') continue;
    std::stringstream ss(line);
    std::string cell;
    std::vector<std::string> f;
    while (std::getline(ss, cell, ',')) f.push_back(cell);
    const int id = std::stoi(f.at(1));
    if (f[0] == "W") {
      cases[id].waypoints.emplace_back(std::stod(f.at(2)), std::stod(f.at(3)), std::stod(f.at(4)));
    } else {
      ASSERT_EQ(f.size(), 14u);
      Step s;
      s.t = std::stod(f[2]);
      for (int k = 0; k < 6; ++k) s.eta(k) = std::stod(f[3 + k]);
      s.depth = std::stod(f[9]);
      s.heading = std::stod(f[10]);
      s.surge = std::stod(f[11]);
      s.sway = std::stod(f[12]);
      s.done = f[13] == "1";
      cases[id].steps.push_back(s);
    }
  }
  ASSERT_EQ(cases.size(), 80u);  // 60 random missions + 20 with a leg that only changes depth

  double worst = 0.0;
  std::size_t steps = 0, finished = 0, max_segment = 0;
  for (const auto& [id, c] : cases) {
    auv::LOSGuidance guidance(c.waypoints);
    for (const Step& s : c.steps) {
      auv::Measurement meas;
      meas.t = s.t;
      meas.eta = s.eta;
      meas.nu.setZero();
      const auv::GuidanceOutput out = guidance.update(meas);
      EXPECT_EQ(out.done, s.done) << "case " << id << " t=" << s.t;
      worst = std::max(worst, ref_difference(out.ref, s.depth, s.heading, s.surge, s.sway));
      ++steps;
    }
    finished += c.steps.back().done ? 1 : 0;
    max_segment = std::max(max_segment, guidance.segment());
  }
  EXPECT_GT(steps, 5000u);
  EXPECT_GT(finished, 30u) << "the sequences should reach the end of their missions";
  EXPECT_GE(max_segment, 3u) << "the sequences should pass several waypoints";
  EXPECT_LT(worst, 1e-9) << "largest reference difference from Python was " << worst;
}
