"""Plant-side thruster model: dead zone, breakout, asymmetric limits, lag (auv/thrusters.py)."""
from dataclasses import replace

import numpy as np
import pytest

from auv.scenarios import CURRENT, GUST, run_mission, run_step
from auv.thrusters import ThrusterConfig
from auv.vehicle import SimulatedVehicle


def test_default_plant_map_is_only_the_clip_to_full_scale():
    cfg = ThrusterConfig()
    u = np.linspace(-80, 80, 161)
    assert np.array_equal(cfg.plant_thrust(u), np.clip(u, -40.0, 40.0))


def test_default_runs_are_unchanged_when_an_explicit_default_config_is_passed():
    a = run_step(seed=3)[0]
    b = run_step(seed=3, thrusters=ThrusterConfig())[0]
    assert np.array_equal(a["eta"], b["eta"]) and np.array_equal(a["u_act"], b["u_act"])


def test_dead_zone_gives_no_thrust_inside_and_breakout_just_outside():
    cfg = ThrusterConfig(dead_zone=2.5, breakout=0.15)
    out = cfg.plant_thrust([0.0, 1.0, -2.5, 2.5, 2.5001, -2.5001, 40.0, -40.0])
    assert np.all(out[:4] == 0.0)
    assert out[4] == pytest.approx(0.15, abs=1e-3) and out[5] == pytest.approx(-0.15, abs=1e-3)
    assert out[6] == pytest.approx(40.0) and out[7] == pytest.approx(-40.0)  # full scale is still full scale


def test_outside_the_dead_zone_the_curve_is_a_straight_line_and_never_decreases():
    cfg = ThrusterConfig(dead_zone=2.5, breakout=0.15)
    u = np.linspace(2.6, 40.0, 200)
    out = cfg.plant_thrust(u)
    assert np.all(np.diff(out) > 0)
    assert np.allclose(np.diff(out, 2), 0.0, atol=1e-12)
    assert np.array_equal(cfg.plant_thrust(-u), -out)  # symmetric when the limits are


def test_forward_and_reverse_limits_clip_the_plant_not_the_command_scale():
    cfg = ThrusterConfig(max_forward=36.4, max_reverse=28.6)
    out = cfg.plant_thrust([40.0, 30.0, -30.0, -40.0, 10.0])
    assert list(out) == [36.4, 30.0, -28.6, -28.6, 10.0]
    assert cfg.forward_limit == 36.4 and cfg.reverse_limit == 28.6


@pytest.mark.parametrize("kw", [dict(dead_zone=-1.0), dict(dead_zone=40.0), dict(dead_zone=float("nan")),
                                dict(breakout=-0.1), dict(breakout=40.0), dict(max_forward=0.0),
                                dict(max_reverse=-5.0), dict(max_forward=float("inf"))])
def test_bad_thruster_parameters_are_rejected(kw):
    with pytest.raises(ValueError):
        ThrusterConfig(**kw)


def test_the_vehicle_applies_the_map_to_what_the_controller_sends_and_the_lag_is_used():
    cfg = ThrusterConfig(dead_zone=2.5, time_constant=0.3, max_reverse=20.0)
    veh = SimulatedVehicle(thrusters=cfg, noise=False)
    veh.send_thrust(np.array([1.0, -1.0, 10.0, -30.0, 0, 0, 0, 0]))
    assert list(veh.cmd[:4]) == [0.0, 0.0, pytest.approx(veh.cmd[2]), -20.0]
    for _ in range(int(0.3 / veh.dt)):  # one time constant: about 63 % of the way
        veh.advance()
    assert veh.true_thrust[3] == pytest.approx(-20.0 * (1 - np.exp(-1.0)), rel=0.02)


def test_a_vehicle_with_the_t200_like_imperfections_still_finishes_the_mission_without_nan():
    cfg = ThrusterConfig(dead_zone=2.5, breakout=0.15, max_forward=36.4, max_reverse=28.6)
    log, _, cte, s = run_mission(CURRENT, GUST, seed=4, thrusters=cfg)
    assert np.all(np.isfinite(log["eta"])) and s["cross_track_max_m"] < 2.0
    assert log["t"][-1] < 250.0 - 1.0  # guidance reported done before the time limit
