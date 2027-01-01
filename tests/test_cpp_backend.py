"""The C++ control core, driven from Python (needs the compiled module auv/_auv_cpp).

Skipped when the module is not built; the `cpp` job in CI builds it and runs these. The C++ unit and
parity tests (ctest) cover the C++ code on its own; these cover the Python <-> C++ boundary and
check that a closed loop with the C++ core is the same loop.
"""
import numpy as np
import pytest

from auv.backends import (BACKENDS, cpp_available, make_allocator, make_controller, make_guidance)
from auv.controller import Gains
from auv.interfaces import Measurement, Reference
from auv.scenarios import CURRENT, GUST, WAYPOINTS, run_mission, run_step
from auv.thrusters import ThrusterConfig

needs_cpp = pytest.mark.skipif(not cpp_available(), reason="auv/_auv_cpp is not built (docs/cpp_build.md)")


def test_unknown_backend_is_rejected():
    for factory in (lambda: make_controller("fortran"), lambda: make_allocator("fortran"),
                    lambda: make_guidance("fortran", WAYPOINTS)):
        with pytest.raises(ValueError, match="fortran"):
            factory()
    assert BACKENDS == ("python", "cpp")


@needs_cpp
def test_allocator_matches_including_saturation():
    rng = np.random.default_rng(0)
    py, cpp = ThrusterConfig(), make_allocator("cpp")
    for scale in (1.0, 30.0, 400.0):
        for _ in range(50):
            tau = rng.normal(size=6) * scale
            assert np.allclose(cpp.allocate(tau), py.allocate(tau), rtol=0, atol=1e-9)


@needs_cpp
@pytest.mark.parametrize("gains", [Gains(), Gains(heading_rate=None), Gains(depth=(80.0, 5.0, 60.0), heading_rate=np.radians(30)),
                                   Gains(attitude_ki=6.0),
                                   Gains(munk_added=(5.5, 12.7, 14.57), munk_limit=0.5)])
def test_controller_follows_the_python_controller_step_by_step(gains):
    rng = np.random.default_rng(1)
    py, cpp = make_controller("python", gains), make_controller("cpp", gains)
    for i in range(300):
        meas = Measurement(t=0.02 * i, eta=np.array([0, 0, 1.0, *rng.uniform(-.3, .3, 2), rng.uniform(-3, 3)]),
                           nu=rng.normal(size=6) * 0.2)
        ref = Reference(depth=rng.uniform(0, 3), heading=rng.uniform(-3, 3), surge=rng.uniform(-.5, .5),
                        sway=rng.uniform(-.5, .5))
        assert np.allclose(cpp.update(meas, ref, 0.02), py.update(meas, ref, 0.02), rtol=0, atol=1e-9)
    cpp.reset()
    py.reset()
    assert np.allclose(cpp.update(meas, ref, 0.02), py.update(meas, ref, 0.02), rtol=0, atol=1e-9)


@needs_cpp
def test_guidance_wrapper_reports_path_and_done_like_python():
    py, cpp = make_guidance("python", WAYPOINTS), make_guidance("cpp", WAYPOINTS)
    assert cpp.path is None and py.path is None
    meas = Measurement(t=0.0, eta=np.array([0.0, 0.0, 0.5, 0, 0, 0.0]), nu=np.zeros(6))
    (rp, dp), (rc, dc) = py.update(meas), cpp.update(meas)
    assert dp == dc is False
    assert np.allclose(cpp.path, py.path)
    assert (rp.depth, rp.heading, rp.surge, rp.sway) == pytest.approx((rc.depth, rc.heading, rc.surge, rc.sway), abs=1e-12)


@needs_cpp
def test_step_scenario_is_the_same_closed_loop():
    lp, mp = run_step(seed=3)
    lc, mc = run_step(seed=3, backend="cpp")
    assert len(lp["t"]) == len(lc["t"])
    assert np.abs(lp["eta"] - lc["eta"]).max() < 1e-9
    assert np.abs(lp["u_cmd"] - lc["u_cmd"]).max() < 1e-9
    assert mc["heading_step_0_to_60deg"]["overshoot_pct"] == pytest.approx(mp["heading_step_0_to_60deg"]["overshoot_pct"], abs=1e-9)


@needs_cpp
def test_mission_is_the_same_closed_loop_and_completes():
    lp, path_p, cte_p, sp = run_mission(CURRENT, GUST, seed=4)
    lc, path_c, cte_c, sc = run_mission(CURRENT, GUST, seed=4, backend="cpp")
    assert len(lp["t"]) == len(lc["t"])
    assert np.allclose(path_p, path_c)
    assert np.abs(lp["eta"] - lc["eta"]).max() < 1e-9
    for k in sp:
        assert sc[k] == pytest.approx(sp[k], rel=1e-9, abs=1e-9)
    assert sc["mission_time_s"] < 250.0  # it finished by itself, it did not run out of time


@pytest.mark.parametrize("backend", BACKENDS)
def test_both_backends_reject_the_same_bad_guidance_input(backend):
    nan = float("nan")
    for wps, kw in (([], {}), ([(1, 0, 0), (nan, 0, 0)], {}), ([(1, 0, 0)], {"lookahead": 0.0}),
                    ([(1, 0, 0)], {"cruise": -0.1}), ([(1, 0, 0)], {"max_depth_rate": -0.1})):
        if backend == "cpp" and not cpp_available():
            pytest.skip("auv/_auv_cpp is not built (docs/cpp_build.md)")
        with pytest.raises(ValueError):
            make_guidance(backend, wps, **kw)


@needs_cpp
def test_a_mission_with_dive_legs_is_the_same_closed_loop():
    from auv.sim import run
    from auv.vehicle import SimulatedVehicle
    wps = [(4, 0, 1.0), (4, 0, 3.0), (4, 4, 3.0), (4, 4, 1.5)]
    logs = {}
    for backend in BACKENDS:
        veh = SimulatedVehicle(seed=11, eta0=[0, 0, 0.5, 0, 0, 0])
        guid = make_guidance(backend, wps)
        logs[backend] = run(veh, make_controller(backend), make_allocator(backend), guid.update, 200.0)
    py, cpp = logs["python"], logs["cpp"]
    assert len(py["t"]) == len(cpp["t"]) and py["t"][-1] < 199.0
    assert np.all(np.isfinite(cpp["eta"]))
    assert np.allclose(py["eta"], cpp["eta"], rtol=0, atol=1e-9)


@needs_cpp
def test_mission_with_the_attitude_integral_is_the_same_closed_loop():
    g = Gains(attitude=(8.0, 2.1), attitude_ki=6.0)
    lp, _, _, sp = run_mission(CURRENT, GUST, seed=4, gains=g)
    lc, _, _, sc = run_mission(CURRENT, GUST, seed=4, gains=g, backend="cpp")
    assert len(lp["t"]) == len(lc["t"])
    assert np.abs(lp["eta"] - lc["eta"]).max() < 1e-9
    assert np.abs(lp["u_cmd"] - lc["u_cmd"]).max() < 1e-9


@needs_cpp
def test_both_backends_reject_bad_munk_parameters():
    for bad in (dict(munk_limit=-1.0), dict(munk_added=(1.0, float("nan"), 3.0))):
        for backend in ("python", "cpp"):
            with pytest.raises(ValueError):
                make_controller(backend, Gains(**bad))


@needs_cpp
def test_mission_with_munk_feedforward_is_the_same_closed_loop():
    g = Gains(munk_added=(5.5, 12.7, 14.57))
    lp, _, _, _ = run_mission(CURRENT, GUST, seed=4, gains=g)
    lc, _, _, _ = run_mission(CURRENT, GUST, seed=4, gains=g, backend="cpp")
    assert len(lp["t"]) == len(lc["t"])
    assert np.abs(lp["eta"] - lc["eta"]).max() < 1e-9
    assert np.abs(lp["u_cmd"] - lc["u_cmd"]).max() < 1e-9


@needs_cpp
def test_the_cpp_controller_refuses_an_estimated_relative_velocity_with_the_feedforward_on():
    from auv.interfaces import Measurement, Reference
    ref = Reference(depth=2.0, heading=0.0, surge=0.0, sway=0.0)
    meas = Measurement(0.0, np.array([0, 0, 2.0, 0, 0, 0]), np.array([0.5, 0, 0.1, 0, 0, 0]), v_rel=np.array([0.2, 0, 0.1]))
    with pytest.raises(NotImplementedError):
        make_controller("cpp", Gains(munk_added=(5.5, 12.7, 14.57))).update(meas, ref, 0.02)
    make_controller("cpp", Gains()).update(meas, ref, 0.02)  # without the feedforward nothing reads it


@needs_cpp
def test_both_allocators_agree_with_failed_and_weak_thrusters_and_reject_bad_effectiveness():
    from auv.backends import make_allocator
    py, cpp = make_allocator("python"), make_allocator("cpp")
    rng = np.random.default_rng(5)
    for _ in range(300):
        tau = rng.normal(size=6) * rng.choice([3, 30, 200])
        e = rng.choice([0.0, 0.05, 0.3, 1.0, 1.5], size=8)
        assert np.abs(py.allocate(tau, e) - cpp.allocate(tau, e)).max() < 1e-9
    for a in (py, cpp):
        with pytest.raises(ValueError):
            a.allocate(np.zeros(6), np.array([1, 1, 1, 0.01, 1, 1, 1, 1.0]))


@needs_cpp
def test_a_mission_with_a_thruster_failure_is_the_same_closed_loop_in_both_backends():
    kw = dict(seed=2, faults=[(20.0, 1, 0.0), (40.0, 6, 0.4)], fault_knowledge="oracle")
    lp, _, _, _ = run_mission(CURRENT, GUST, **kw)
    lc, _, _, _ = run_mission(CURRENT, GUST, backend="cpp", **kw)
    assert len(lp["t"]) == len(lc["t"])
    assert np.abs(lp["eta"] - lc["eta"]).max() < 1e-9
    assert np.abs(lp["u_cmd"] - lc["u_cmd"]).max() < 1e-9
