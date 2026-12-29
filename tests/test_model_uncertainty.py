"""The model-error hooks (thrust_gain, VehicleParams) and a tiny run of the study itself."""
import sys
from pathlib import Path

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "experiments"))

import model_uncertainty as mu  # noqa: E402
from auv.scenarios import CURRENT, GUST, run_mission  # noqa: E402
from auv.thrusters import ThrusterConfig  # noqa: E402
from auv.vehicle import SimulatedVehicle, VehicleParams  # noqa: E402


def test_unit_thrust_gain_changes_nothing():
    a, *_ = run_mission(CURRENT, GUST, seed=4)
    b, *_ = run_mission(CURRENT, GUST, seed=4, thrust_gain=np.ones(8))
    assert np.array_equal(a["eta"], b["eta"])


def test_thrust_gain_scales_the_force_the_vehicle_gets():
    cmd = np.zeros(8)
    cmd[:4] = 20.0
    full, half = SimulatedVehicle(noise=False), SimulatedVehicle(noise=False, thrust_gain=0.5)
    for v in (full, half):
        v.send_thrust(cmd)
        for _ in range(100):
            v.advance()
    assert 0.0 < half.true_nu[0] < full.true_nu[0]
    dead = SimulatedVehicle(noise=False, thrust_gain=np.r_[np.zeros(4), np.ones(4)])
    dead.send_thrust(cmd)
    for _ in range(100):
        dead.advance()
    assert abs(dead.true_nu[0]) < 1e-9          # the thrusters that were commanded are dead


def test_bad_thrust_gain_is_rejected():
    with pytest.raises(ValueError):
        SimulatedVehicle(thrust_gain=-0.1)
    with pytest.raises(ValueError):
        SimulatedVehicle(thrust_gain=float("nan"))


def test_perturbations_change_what_they_say_they_change():
    nom = VehicleParams()
    p, g = mu.make_vehicle({"mass": 30})
    assert p.m == pytest.approx(nom.m * 1.3) and p.W == nom.W and p.B == nom.B and np.all(g == 1.0)
    p, _ = mu.make_vehicle({"net_buoyancy": -4})
    assert p.B == nom.B - 4 and p.W == nom.W
    p, _ = mu.make_vehicle({"cb_offset_x": 3})
    assert p.r_b == (0.03, 0.0, nom.r_b[2])
    p, g = mu.make_vehicle({"thrust_gain": -30})
    assert np.allclose(g, 0.7) and p == nom
    with pytest.raises(KeyError):
        mu.make_vehicle({"colour": 1})


def test_a_tiny_study_runs_and_reports_finite_numbers():
    res = mu.run_study(factors=["drag"], levels={"drag": [30]}, seeds=1, draws=2, workers=1, log=lambda *_: None)
    assert res["nominal"]["completed_rate"] == 1.0
    agg = res["sweeps"]["drag"]["30"]
    assert all(np.isfinite(agg[k]["mean"]) for k in mu.METRICS)
    assert len(res["monte_carlo"]["runs"]) == 2
