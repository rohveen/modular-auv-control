// Line-of-sight waypoint guidance: Measurement -> (Reference, done).
// Mirrors LOSGuidance in auv/guidance.py.
//
// The path is the start point (the position at the first update) followed by the waypoints. The
// guidance steers toward the point on the current segment a fixed lookahead distance ahead of the
// vehicle's cross-track offset, advances to the next segment when the vehicle is within `accept` of
// the segment end (or has passed it), and reports `done` on the last segment.
//
// A segment with the same x-y as the previous point is a pure depth change: it has no direction, so
// the vehicle heads straight for the point and the depth reference goes to the segment's depth
// (rate limited).
#pragma once

#include <optional>
#include <vector>

#include "auv/controller.hpp"  // Measurement, Reference
#include "auv/types.hpp"

namespace auv {

struct GuidanceParams {
  double cruise = 0.5;          // surge speed on a straight leg [m/s]
  double lookahead = 2.0;       // lookahead distance [m]
  double accept = 1.0;          // switch to the next segment within this distance of its end [m]
  double finish_radius = 0.5;   // mission is done within this distance of the last waypoint [m]
  double max_depth_rate = 0.5;  // maximum rate of change of the depth reference [m/s]
};

struct GuidanceOutput {
  Reference ref;
  bool done = false;
};

class LOSGuidance {
 public:
  // Throws std::invalid_argument for an empty waypoint list, a non-finite waypoint, a lookahead that
  // is not positive, or a negative cruise speed or max_depth_rate.
  explicit LOSGuidance(std::vector<Vec3> waypoints, const GuidanceParams& params = GuidanceParams());

  GuidanceOutput update(const Measurement& meas);

  // Start point plus waypoints; empty until the first update.
  const std::vector<Vec3>& path() const { return path_; }
  // Index of the segment being followed.
  std::size_t segment() const { return segment_; }

 private:
  // Move the depth reference toward z_target by at most max_depth_rate * dt.
  double limited_depth(double z_target, double dt);

  std::vector<Vec3> waypoints_;
  GuidanceParams p_;
  std::vector<Vec3> path_;
  std::size_t segment_ = 0;
  double last_heading_ = 0.0;
  std::optional<double> last_z_d_;  // previous depth reference, for rate limiting
  std::optional<double> last_t_;    // time of the previous update, to get the real step size
};

}  // namespace auv
