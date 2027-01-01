"""Thruster faults: injection in the simulated vehicle and fault-aware allocation."""
import numpy as np
import pytest

from auv.scenarios import run_mission, run_step
from auv.thrusters import NAMES, ThrusterConfig
from auv.vehicle import SimulatedVehicle


def test_no_effectiveness_and_all_ones_give_the_original_allocation():
    cfg = ThrusterConfig()
    tau = np.array([5.0, -3.0, 8.0, 0.4, -0.2, 0.7])
    assert np.allclose(cfg.allocate(tau, np.ones(8)), cfg.allocate(tau), atol=1e-12)


@pytest.mark.parametrize("dead", range(8))
def test_a_dead_thruster_gets_no_command_and_the_others_still_deliver_the_request(dead):
    cfg = ThrusterConfig()
    tau = np.array([6.0, -4.0, 9.0, 0.5, -0.3, 0.8])
    e = np.ones(8)
    e[dead] = 0.0
    u = cfg.allocate(tau, e)
    assert u[dead] == 0.0, NAMES[dead]
    assert np.allclose(cfg.B @ (e * u), tau, atol=1e-9)


def test_a_weak_thruster_is_asked_for_more():
    cfg = ThrusterConfig()
    tau = np.array([6.0, -4.0, 9.0, 0.5, -0.3, 0.8])
    e = np.ones(8)
    e[4] = 0.5
    assert np.allclose(cfg.B @ (e * cfg.allocate(tau, e)), tau, atol=1e-9)


def test_two_failed_vertical_thrusters_lose_a_degree_of_freedom_but_stay_finite():
    cfg = ThrusterConfig()
    e = np.ones(8)
    e[[4, 5]] = 0.0
    tau = np.array([0.0, 0.0, 10.0, 1.0, -3.0, 0.0])  # heave, roll and pitch: three independent demands from two thrusters
    u = cfg.allocate(tau, e)
    assert np.all(np.isfinite(u)) and u[4] == 0.0 and u[5] == 0.0
    assert np.linalg.norm(cfg.B @ (e * u) - tau) > 0.1  # the request cannot be met


def test_saturation_keeps_the_direction_with_a_failed_thruster():
    cfg = ThrusterConfig()
    e = np.ones(8)
    e[2] = 0.0
    tau = np.array([400.0, -300.0, 500.0, 5.0, -3.0, 8.0])
    u = cfg.allocate(tau, e)
    assert abs(np.abs(u).max() - cfg.max_thrust) < 1e-9
    got = cfg.B @ (e * u)
    assert abs(got @ tau / (np.linalg.norm(got) * np.linalg.norm(tau)) - 1.0) < 1e-9


@pytest.mark.parametrize("bad", [-0.1, 0.01, 2.5, float("nan"), float("inf")])
def test_effectiveness_that_is_neither_zero_nor_in_range_is_rejected(bad):
    e = np.ones(8)
    e[3] = bad
    with pytest.raises(ValueError):
        ThrusterConfig().allocate(np.zeros(6), e)
    with pytest.raises(ValueError):
        ThrusterConfig().allocate(np.zeros(6), np.ones(7))


def test_an_injected_fault_switches_a_thruster_off_at_its_time_and_not_before():
    cmd = np.zeros(8)
    cmd[0] = 10.0
    def surge_speed(faults, t_end=4.0):
        veh = SimulatedVehicle(noise=False, faults=faults)
        while veh.t < t_end:
            veh.send_thrust(cmd)
            veh.advance()
        return veh.x[6]
    healthy, dead_at_2, dead_at_0 = surge_speed(()), surge_speed([(2.0, 0, 0.0)]), surge_speed([(0.0, 0, 0.0)])
    assert healthy > dead_at_2 > 0.0 and abs(dead_at_0) < 1e-12
    veh = SimulatedVehicle(noise=False, faults=[(1.0, 2, 0.0), (3.0, 2, 0.5)])
    assert veh.fault_effectiveness(0.5)[2] == 1.0 and veh.fault_effectiveness(2.0)[2] == 0.0 and veh.fault_effectiveness(3.0)[2] == 0.5


@pytest.mark.parametrize("bad", [[(-1.0, 0, 0.0)], [(1.0, 8, 0.0)], [(1.0, 0, -0.5)], [(float("nan"), 0, 0.0)]])
def test_bad_faults_are_rejected(bad):
    with pytest.raises(ValueError):
        SimulatedVehicle(faults=bad)


def test_default_runs_do_not_change_and_the_oracle_with_no_fault_is_the_same_run():
    a = run_step(seed=3)[0]
    b = run_step(seed=3, faults=(), fault_knowledge="oracle")[0]
    assert np.allclose(a["eta"], b["eta"], atol=1e-9) and np.allclose(a["u_cmd"], b["u_cmd"], atol=1e-9)
    with pytest.raises(ValueError):
        run_step(seed=3, fault_knowledge="psychic")


def test_knowing_about_a_dead_vertical_thruster_keeps_the_vehicle_level():
    fault = [(5.0, 4, 0.0)]  # V_FR dies at 5 s; the depth step is at 1 s
    blind, _ = run_step(seed=3, faults=fault)
    aware, _ = run_step(seed=3, faults=fault, fault_knowledge="oracle")
    after = lambda log: np.degrees(np.abs(log["eta"][log["t"] > 5.0][:, 3:5]).max())  # tilt once the thruster has failed
    assert np.all(np.isfinite(aware["eta"])) and after(aware) < 1.0 < after(blind)
    assert aware["u_cmd"][-1][4] == 0.0
