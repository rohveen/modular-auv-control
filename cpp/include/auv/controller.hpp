// Cascaded PID controller: Measurement + Reference -> generalized force/torque tau (6).
// Mirrors auv/controller.py line by line, so the Python and C++ versions can be compared.
// Derivative terms use measured velocities, not differentiated positions. The controller knows
// nothing about the simulator or the thrusters.
#pragma once

#include <array>
#include <optional>

#include "auv/heading_filter.hpp"
#include "auv/types.hpp"

namespace auv {

struct Measurement {
  double t = 0.0;  // time [s]
  Vec6 eta;        // x y z roll pitch yaw   (m, rad), world NED
  Vec6 nu;         // u v w p q r            (m/s, rad/s), body frame
};

struct Reference {
  double depth = 0.0;    // desired z [m] (positive down)
  double heading = 0.0;  // desired yaw [rad]
  double surge = 0.0;    // desired body surge speed [m/s]
  double sway = 0.0;     // desired body sway speed [m/s]
};

struct Pid { double kp, ki, kd; };
struct Pd { double kp, kd; };
struct Pi { double kp, ki; };

struct Gains {
  Pid depth{60.0, 8.0, 70.0};     // kp [N/m], ki [N/(m s)], kd [N s/m]
  Pid heading{4.0, 0.8, 3.0};     // kp [N m/rad], ki [N m/(rad s)], kd [N m s/rad]
  Pd attitude{4.0, 1.5};          // roll and pitch leveling: kp [N m/rad], kd [N m s/rad]
  std::optional<std::array<double, 3>> munk_added;  // assumed added mass (surge, sway, heave) [kg]; none = off
  double munk_limit = 1.5;        // [N m] cap on each Munk feedforward torque
  double attitude_ki = 0.0;       // roll and pitch integral gain [N m/(rad s)]; 0 makes the loop a PD
  Pi surge{40.0, 10.0};           // body-frame surge speed: kp [N s/m], ki [N/m]
  Pi sway{40.0, 10.0};            // body-frame sway speed:  kp [N s/m], ki [N/m]
  struct { double depth = 40.0, heading = 1.5, attitude = 4.0, speed = 20.0; } i_limit;  // [N], [N m], [N m], [N]
  struct { double depth = 0.3, heading = deg2rad(20.0), attitude = deg2rad(20.0); } i_zone;  // [m], [rad], [rad]
  // Heading reference rate limit [rad/s]; std::nullopt disables the filter.
  std::optional<double> heading_rate = deg2rad(50.0);
};

class VehicleController {
 public:
  explicit VehicleController(const Gains& gains = Gains());

  void reset();  // clears the integrators

  // One control step of length dt [s].
  Vec6 update(const Measurement& meas, const Reference& ref, double dt);

 private:
  Gains g_;
  std::optional<HeadingRefFilter> heading_filter_;
  double i_depth_ = 0.0, i_head_ = 0.0, i_surge_ = 0.0, i_sway_ = 0.0;
  double i_roll_ = 0.0, i_pitch_ = 0.0;
};

}  // namespace auv
