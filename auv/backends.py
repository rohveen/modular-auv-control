"""Choose between the Python and the C++ implementation of the control core.

The simulator, scenarios and plots are always Python. `backend="cpp"` swaps the allocator, the
controller and the guidance for the C++ versions (cpp/), through the pybind11 module
`auv._auv_cpp`. The wrappers below have the same interface as the Python classes, so
`auv.sim.run` and the scenarios do not know which one they are driving.

Build the module once (see docs/cpp_build.md):

    cmake -S . -B build -DCMAKE_BUILD_TYPE=Release -DAUV_BUILD_PYTHON=ON \
          -Dpybind11_DIR=$(python -m pybind11 --cmakedir)
    cmake --build build
"""
import numpy as np

from .controller import Gains, VehicleController
from .guidance import LOSGuidance
from .interfaces import Reference
from .thrusters import ThrusterConfig

BACKENDS = ("python", "cpp")


def cpp_module():
    """The compiled module, or a RuntimeError that says how to build it."""
    try:
        from . import _auv_cpp
    except ImportError as exc:
        raise RuntimeError(
            "backend='cpp' needs the compiled module auv/_auv_cpp. Build it with "
            "`cmake -S . -B build -DCMAKE_BUILD_TYPE=Release -DAUV_BUILD_PYTHON=ON "
            "-Dpybind11_DIR=$(python -m pybind11 --cmakedir) && cmake --build build` "
            "(details in docs/cpp_build.md)."
        ) from exc
    return _auv_cpp


def cpp_available():
    try:
        cpp_module()
    except RuntimeError:
        return False
    return True


class CppController:
    """auv.controller.VehicleController, running in C++."""

    def __init__(self, gains=None):
        g = gains or Gains()
        self._munk = g.munk_added is not None
        lim, zone = g.i_limit, g.i_zone
        self._c = cpp_module().Controller(
            depth=tuple(g.depth), heading=tuple(g.heading), attitude=tuple(g.attitude),
            attitude_ki=float(g.attitude_ki),
            surge=tuple(g.surge), sway=tuple(g.sway),
            i_limit=(lim["depth"], lim["heading"], lim["attitude"], lim["speed"]),
            i_zone=(zone["depth"], zone["heading"], zone["attitude"]),
            heading_rate=None if g.heading_rate is None else float(g.heading_rate),
            munk_added=None if g.munk_added is None else tuple(float(a) for a in g.munk_added),
            munk_limit=float(g.munk_limit))

    def reset(self):
        self._c.reset()

    def update(self, meas, ref, dt):
        if meas.v_rel is not None and self._munk:
            raise NotImplementedError("the C++ controller does not take an estimated water-relative velocity yet")
        return self._c.update(float(meas.t), meas.eta, meas.nu, float(ref.depth), float(ref.heading),
                              float(ref.surge), float(ref.sway), float(dt))


class CppGuidance:
    """auv.guidance.LOSGuidance, running in C++."""

    def __init__(self, waypoints, cruise=0.5, lookahead=2.0, accept=1.0, finish_radius=0.5,
                 max_depth_rate=0.5):
        self._g = cpp_module().Guidance([np.asarray(w, float) for w in waypoints], cruise, lookahead,
                                        accept, finish_radius, max_depth_rate)

    @property
    def path(self):
        """(N+1, 3) array once started: start point + waypoints; None before the first update."""
        path = self._g.path
        return np.array(path) if len(path) else None

    def update(self, meas):
        depth, heading, surge, sway, done = self._g.update(float(meas.t), meas.eta, meas.nu)
        return Reference(depth=depth, heading=heading, surge=surge, sway=sway), done


class CppAllocator:
    """The `allocate` part of auv.thrusters.ThrusterConfig, running in C++."""

    def __init__(self, config=None):
        config = config or ThrusterConfig()
        self._a = cpp_module().Allocator(np.asarray(config.B, float), float(config.max_thrust))

    def allocate(self, tau, effectiveness=None):
        e = None if effectiveness is None else np.asarray(effectiveness, float)
        return self._a.allocate(np.asarray(tau, float), e)


def _check(backend):
    if backend not in BACKENDS:
        raise ValueError(f"unknown backend {backend!r}; choose one of {BACKENDS}")


def make_controller(backend, gains=None):
    _check(backend)
    return CppController(gains) if backend == "cpp" else VehicleController(gains)


def make_guidance(backend, waypoints, **kwargs):
    _check(backend)
    return (CppGuidance if backend == "cpp" else LOSGuidance)(waypoints, **kwargs)


def make_allocator(backend, config=None):
    _check(backend)
    return CppAllocator(config) if backend == "cpp" else (config or ThrusterConfig())
