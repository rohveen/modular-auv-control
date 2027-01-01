// Python module `auv._auv_cpp`: the C++ allocator, controller and guidance, so the Python
// simulator can run closed loops with them (`backend="cpp"`, see auv/backends.py).
//
// The classes take and return plain numbers and NumPy arrays. Eigen vectors convert to and from
// 1-D arrays; copies are made at the boundary, which is cheap at these sizes (6 or 8 numbers).
#include <pybind11/eigen.h>
#include <pybind11/pybind11.h>
#include <pybind11/stl.h>

#include <array>
#include <cmath>
#include <stdexcept>
#include <optional>
#include <tuple>
#include <vector>

#include "auv/allocator.hpp"
#include "auv/controller.hpp"
#include "auv/guidance.hpp"

namespace py = pybind11;

namespace {

using Triple = std::array<double, 3>;
using Pair = std::array<double, 2>;
using Quad = std::array<double, 4>;

auv::Measurement measurement(double t, const auv::Vec6& eta, const auv::Vec6& nu) {
  auv::Measurement m;
  m.t = t;
  m.eta = eta;
  m.nu = nu;
  return m;
}

}  // namespace

PYBIND11_MODULE(_auv_cpp, m) {
  m.doc() = "C++ control core (allocator, controller, guidance) of modular-auv-control";

  py::class_<auv::Allocator>(m, "Allocator")
      .def(py::init<const auv::Mat6x8&, double>(), py::arg("B"), py::arg("max_thrust") = 40.0)
      .def("allocate", [](const auv::Allocator& a, const auv::Vec6& tau, const std::optional<auv::Vec8>& e) {
             return a.allocate(tau, e);
           }, py::arg("tau"), py::arg("effectiveness") = py::none())
      .def_property_readonly("max_thrust", &auv::Allocator::max_thrust);
  m.def("default_B", &auv::default_B, "The default 6x8 thruster configuration matrix");

  // Gains use the same layout as auv.controller.Gains: tuples in the documented order.
  py::class_<auv::VehicleController>(m, "Controller")
      .def(py::init([](Triple depth, Triple heading, Pair attitude, double attitude_ki, Pair surge, Pair sway,
                       Quad i_limit, Triple i_zone, std::optional<double> heading_rate,
                       std::optional<Triple> munk_added, double munk_limit) {
             if (!(std::isfinite(munk_limit) && munk_limit >= 0.0)) {
               throw std::invalid_argument("munk_limit must be finite and not negative");
             }
             if (munk_added) {
               for (double a : *munk_added) {
                 if (!std::isfinite(a)) throw std::invalid_argument("munk_added must be three finite added masses");
               }
             }
             auv::Gains g;
             g.depth = {depth[0], depth[1], depth[2]};
             g.heading = {heading[0], heading[1], heading[2]};
             g.attitude = {attitude[0], attitude[1]};
             g.attitude_ki = attitude_ki;
             g.surge = {surge[0], surge[1]};
             g.sway = {sway[0], sway[1]};
             g.i_limit.depth = i_limit[0];
             g.i_limit.heading = i_limit[1];
             g.i_limit.attitude = i_limit[2];
             g.i_limit.speed = i_limit[3];
             g.i_zone.depth = i_zone[0];
             g.i_zone.heading = i_zone[1];
             g.i_zone.attitude = i_zone[2];
             g.heading_rate = heading_rate;
             g.munk_added = munk_added;
             g.munk_limit = munk_limit;
             return auv::VehicleController(g);
           }),
           py::arg("depth"), py::arg("heading"), py::arg("attitude"), py::arg("attitude_ki"), py::arg("surge"),
           py::arg("sway"), py::arg("i_limit"), py::arg("i_zone"), py::arg("heading_rate"), py::arg("munk_added"),
           py::arg("munk_limit"))
      .def("reset", &auv::VehicleController::reset)
      .def(
          "update",
          [](auv::VehicleController& c, double t, const auv::Vec6& eta, const auv::Vec6& nu,
             double depth, double heading, double surge, double sway, double dt) {
            return c.update(measurement(t, eta, nu), auv::Reference{depth, heading, surge, sway}, dt);
          },
          py::arg("t"), py::arg("eta"), py::arg("nu"), py::arg("depth"), py::arg("heading"),
          py::arg("surge"), py::arg("sway"), py::arg("dt"));

  py::class_<auv::LOSGuidance>(m, "Guidance")
      .def(py::init([](const std::vector<auv::Vec3>& waypoints, double cruise, double lookahead,
                       double accept, double finish_radius, double max_depth_rate) {
             auv::GuidanceParams p;
             p.cruise = cruise;
             p.lookahead = lookahead;
             p.accept = accept;
             p.finish_radius = finish_radius;
             p.max_depth_rate = max_depth_rate;
             return auv::LOSGuidance(waypoints, p);
           }),
           py::arg("waypoints"), py::arg("cruise") = 0.5, py::arg("lookahead") = 2.0,
           py::arg("accept") = 1.0, py::arg("finish_radius") = 0.5,
           py::arg("max_depth_rate") = 0.5)
      .def(
          "update",
          [](auv::LOSGuidance& g, double t, const auv::Vec6& eta, const auv::Vec6& nu) {
            const auv::GuidanceOutput out = g.update(measurement(t, eta, nu));
            return std::make_tuple(out.ref.depth, out.ref.heading, out.ref.surge, out.ref.sway,
                                   out.done);
          },
          py::arg("t"), py::arg("eta"), py::arg("nu"))
      .def_property_readonly("path", &auv::LOSGuidance::path);
}
