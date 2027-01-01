"""Water-relative velocity / current estimator (auv/current_estimator.py)."""
import numpy as np
import pytest

from auv.controller import Gains, VehicleController
from auv.current_estimator import RelativeVelocityEstimator
from auv.frames import rot_zyx
from auv.interfaces import Measurement, Reference
from auv.scenarios import CURRENT, GUST, run_mission
from auv.vehicle import SimulatedVehicle, VehicleParams


def _hold_run(current, seconds=90.0, seed=0, estimator=None, noise=False):
    """Hold position at 2 m depth with the default controller in a steady current; returns the log."""
    from auv.sim import run
    from auv.scenarios import make_allocator, make_controller
    veh = SimulatedVehicle(current=current, noise=noise, seed=seed, eta0=[0, 0, 2.0, 0, 0, 0])
    return run(veh, make_controller("python", None), make_allocator("python"),
               lambda m: (Reference(depth=2.0, heading=0.0), False), seconds, estimator=estimator)


def test_the_first_estimate_is_the_measured_ground_velocity():
    est = RelativeVelocityEstimator()
    meas = Measurement(t=0.0, eta=np.zeros(6), nu=np.array([0.3, -0.1, 0.05, 0, 0, 0]))
    assert np.allclose(est.update(meas, None, 0.02), [0.3, -0.1, 0.05])
    assert np.allclose(est.current, 0.0)


def test_no_current_gives_no_current_estimate():
    log = _hold_run((0.0, 0.0, 0.0), seconds=30.0, estimator=RelativeVelocityEstimator())
    assert np.abs(log["vc_est"][-500:]).max() < 0.02
    assert np.abs(log["v_rel_est"][-500:]).max() < 0.02


def test_a_steady_current_is_recovered_while_the_vehicle_holds_position():
    log = _hold_run((0.15, -0.10, 0.0), seconds=90.0, estimator=RelativeVelocityEstimator(q_cur_z=0.002))
    assert np.allclose(log["vc_est"][-250:].mean(axis=0), [0.15, -0.10, 0.0], atol=0.03)
    # holding station in a current means moving through the water at minus the current
    R = rot_zyx(*log["eta"][-1][3:])
    assert np.allclose(log["v_rel_est"][-250:].mean(axis=0), -R.T @ np.array([0.15, -0.10, 0.0]), atol=0.03)


def test_in_the_mission_the_relative_velocity_is_much_closer_than_the_ground_velocity():
    log, _, _, _ = run_mission(CURRENT, GUST, seed=1, estimator=lambda v: RelativeVelocityEstimator(q_cur_z=0.002))
    veh = SimulatedVehicle(current=CURRENT, gust_amp=GUST)
    idx = np.where(log["t"] > 20.0)[0]
    truth = np.array([log["nu"][k][:3] - rot_zyx(*log["eta"][k][3:]).T @ veh.current(log["t"][k])[0] for k in idx])
    err_est = np.sqrt(np.mean(np.sum((log["v_rel_est"][idx] - truth) ** 2, axis=1)))
    err_ground = np.sqrt(np.mean(np.sum((log["meas_nu"][idx][:, :3] - truth) ** 2, axis=1)))
    assert err_est < 0.04 and err_est < err_ground / 4


def test_reset_forgets_everything_and_bad_parameters_are_rejected():
    est = RelativeVelocityEstimator()
    meas = Measurement(t=0.0, eta=np.zeros(6), nu=np.array([0.3, 0.0, 0.0, 0, 0, 0]))
    est.update(meas, None, 0.02)
    est.update(meas, np.ones(8), 0.02)
    est.reset()
    assert np.allclose(est.update(meas, None, 0.02), [0.3, 0.0, 0.0]) and np.allclose(est.thrust, 0.0)
    for bad in (dict(q_acc=-1.0), dict(q_cur=float("nan")), dict(r=0.0), dict(q_cur_z=-0.1)):
        with pytest.raises(ValueError):
            RelativeVelocityEstimator(**bad)


def test_the_controller_feedforward_uses_the_estimated_relative_velocity_when_given():
    g = Gains(munk_added=VehicleParams().added[:3])
    ref = Reference(depth=2.0, heading=0.0, surge=0.0, sway=0.0)
    eta = np.array([0.0, 0.0, 2.0, 0.0, 0.0, 0.0])
    nu = np.array([0.5, 0.0, 0.2, 0.0, 0.0, 0.0])
    ground = VehicleController(g).update(Measurement(0.0, eta, nu), ref, 0.02)
    rel = VehicleController(g).update(Measurement(0.0, eta, nu, v_rel=np.array([0.2, 0.0, 0.2])), ref, 0.02)
    assert abs(ground[4] - 0.5 * 0.2 * (5.5 - 14.57)) < 1e-12
    assert abs(rel[4] - 0.2 * 0.2 * (5.5 - 14.57)) < 1e-12
    plain = VehicleController().update(Measurement(0.0, eta, nu), ref, 0.02)
    assert np.array_equal(rel[[0, 1, 2, 3, 5]], plain[[0, 1, 2, 3, 5]])  # speed, depth, heading and roll loops keep the ground velocity
