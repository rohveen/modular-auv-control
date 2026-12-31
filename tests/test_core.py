import numpy as np

from auv.estimator import DepthKalmanFilter
from auv.controller import HeadingRefFilter, VehicleController
from auv.frames import rot_zyx, wrap
from auv.guidance import LOSGuidance
from auv.interfaces import Measurement, Reference
from auv.scenarios import CURRENT, GUST, run_mission, run_step
from auv.sim import run
from auv.thrusters import ThrusterConfig
from auv.vehicle import SimulatedVehicle, VehicleParams, restoring


def test_allocation_matrix_full_rank():
    assert np.linalg.matrix_rank(ThrusterConfig().B) == 6


def test_allocation_reproduces_request_when_unsaturated():
    cfg = ThrusterConfig()
    tau = np.array([10.0, -5.0, 20.0, 0.5, -0.3, 1.0])
    assert np.allclose(cfg.B @ cfg.allocate(tau), tau, atol=1e-9)


def test_saturation_scaling_preserves_direction():
    cfg = ThrusterConfig()
    tau = np.array([500.0, 200.0, -300.0, 5.0, 5.0, 20.0])
    u = cfg.allocate(tau)
    assert np.max(np.abs(u)) <= cfg.max_thrust + 1e-9
    out = cfg.B @ u
    assert np.allclose(out / np.linalg.norm(out), tau / np.linalg.norm(tau), atol=1e-9)


def test_rotation_is_orthonormal_and_wrap():
    R = rot_zyx(0.3, -0.2, 1.1)
    assert np.allclose(R @ R.T, np.eye(3)) and np.isclose(np.linalg.det(R), 1.0)
    assert np.isclose(wrap(3 * np.pi / 2), -np.pi / 2)


def test_restoring_moment_is_stabilizing():
    p = VehicleParams()
    g_roll = restoring(p, np.array([0, 0, 0, 0.1, 0, 0]))
    g_pitch = restoring(p, np.array([0, 0, 0, 0, 0.1, 0]))
    assert g_roll[3] > 0 and g_pitch[4] > 0  # M nu_dot = -g  ->  opposes the tilt


def test_net_buoyancy_floats_up_at_rest():
    v = SimulatedVehicle(noise=False)
    v.advance()
    assert v.true_nu[2] < 0  # z is down, so negative w = rising
    assert np.isclose(v.true_nu[2] / v.dt, -2.0 / VehicleParams().mass_diag()[2], rtol=1e-2)


def test_free_decay_loses_energy():
    v = SimulatedVehicle(noise=False)
    v.x[6:9] = [1.0, 0.5, 0.0]
    v0 = np.linalg.norm(v.true_nu[:3])
    for _ in range(200):
        v.advance()
    assert np.linalg.norm(v.true_nu[:3]) < v0


def test_depth_hold_converges_with_current_and_noise():
    v = SimulatedVehicle(current=(0.2, -0.1, 0.0), gust_amp=0.05, seed=1, eta0=[0, 0, 0.5, 0, 0, 0])
    log = run(v, VehicleController(), ThrusterConfig(),
              lambda m: (Reference(depth=2.0, heading=0.0), False), 30.0)
    assert abs(log["eta"][-1, 2] - 2.0) < 0.05
    assert np.max(np.abs(log["eta"][:, 3:5])) < np.radians(10)


def test_heading_filter_starts_from_measured_heading():
    f = HeadingRefFilter(max_rate=np.radians(50.0))
    # first update after construction: state is taken from the measurement, then moves toward target
    out = f.update(np.radians(90.0), np.radians(90.0), 0.02)
    assert np.isclose(out, np.radians(90.0))
    f.reset()
    assert f.psi_f is None
    # after reset it re-initialises from the new measurement, not from a stale value or zero
    out = f.update(np.radians(10.0), np.radians(-45.0), 0.02)
    assert np.isclose(out, np.radians(-45.0) + np.radians(50.0) * 0.02)


def test_heading_filter_takes_shortest_way_around():
    f = HeadingRefFilter(max_rate=np.radians(50.0))
    out = f.update(np.radians(-170.0), np.radians(170.0), 0.1)  # 20 deg apart across +-180
    assert np.isclose(out, wrap(np.radians(170.0) + np.radians(5.0)))


def test_heading_hold_from_nonzero_heading_does_not_swing():
    # regression: the filter used to start at 0 deg, so holding 90 deg dragged the vehicle to ~50 deg
    psi0 = np.pi / 2
    v = SimulatedVehicle(seed=1, eta0=[0, 0, 1.0, 0, 0, psi0])
    log = run(v, VehicleController(), ThrusterConfig(),
              lambda m: (Reference(depth=1.0, heading=psi0), False), 10.0)
    err = np.degrees(np.abs(wrap(log["eta"][:, 5] - psi0)))
    assert err.max() < 1.0


def test_log_separates_measured_estimated_and_true_depth():
    def go(filt):
        v = SimulatedVehicle(seed=3, eta0=[0, 0, 1.0, 0, 0, 0])
        return run(v, VehicleController(), ThrusterConfig(),
                   lambda m: (Reference(depth=1.0, heading=0.0), False), 5.0, depth_filter=filt)

    log = go(DepthKalmanFilter(q=0.03, r=1e-4))
    true = log["eta"][:, 2]
    assert not np.allclose(log["depth_est"], true)              # the estimate is not the true state
    assert not np.allclose(log["depth_est"], log["depth_raw"])  # nor the raw measurement
    # the filter smooths: estimate scatter is below measurement scatter
    assert np.std(np.diff(log["depth_est"])) < np.std(np.diff(log["depth_raw"]))
    # without a filter the controller sees the raw measurement
    log0 = go(None)
    assert np.array_equal(log0["depth_est"], log0["depth_raw"])


def test_depth_filter_tracks_a_ramp_without_lag_and_estimates_rate():
    f = DepthKalmanFilter(q=0.03, r=1e-4)
    for k in range(500):
        est = f.update(0.5 + 0.4 * k * 0.02, 0.02)   # noiseless 0.4 m/s descent
    assert abs(est - (0.5 + 0.4 * 499 * 0.02)) < 1e-3
    assert abs(f.rate - 0.4) < 1e-3


def test_depth_filter_reduces_sensor_noise_on_constant_depth():
    rng = np.random.default_rng(0)
    f = DepthKalmanFilter(q=0.03, r=1e-4)
    est = np.array([f.update(2.0 + rng.normal(0.0, 0.01), 0.02) for _ in range(3000)])
    assert np.sqrt(np.mean((est[500:] - 2.0) ** 2)) < 0.5 * 0.01


def test_depth_filter_starts_from_first_sample_and_resets():
    f = DepthKalmanFilter()
    assert f.update(3.0, 0.02) == 3.0
    f.update(3.1, 0.02)
    f.reset()
    assert f.update(1.0, 0.02) == 1.0


def _meas(t, x, z=0.0):
    return Measurement(t=t, eta=np.array([x, 0.0, z, 0.0, 0.0, 0.0]), nu=np.zeros(6))


def test_depth_reference_rate_limit_uses_the_real_time_step():
    g = LOSGuidance([(100.0, 0.0, 5.0)], max_depth_rate=0.5)
    g.update(_meas(0.0, 0.0))                  # start of the leg: reference starts at the current depth, 0 m
    ref, _ = g.update(_meas(0.1, 50.0))        # target depth jumps to 2.5 m; 0.1 s elapsed -> 0.05 m allowed
    assert np.isclose(ref.depth, 0.05)
    ref, _ = g.update(_meas(0.3, 50.0))        # 0.2 s elapsed -> 0.1 m more
    assert np.isclose(ref.depth, 0.15)
    ref, _ = g.update(_meas(0.3, 50.0))        # no time elapsed -> no movement
    assert np.isclose(ref.depth, 0.15)
    ref, _ = g.update(_meas(0.2, 50.0))        # clock stepping backwards must not move it either
    assert np.isclose(ref.depth, 0.15)


def test_depth_reference_never_exceeds_rate_limit_in_closed_loop():
    wps = [(8, 0, 2.0), (8, 8, 3.0)]
    g = LOSGuidance(wps, max_depth_rate=0.3)
    v = SimulatedVehicle(seed=5, dt=0.05, eta0=[0, 0, 0.5, 0, 0, 0])   # not the default 0.02 s
    log = run(v, VehicleController(), ThrusterConfig(), g.update, 60.0)
    assert np.abs(np.diff(log["ref_depth"])).max() <= 0.3 * 0.05 + 1e-9


def test_step_scenario_is_reproducible_by_default():
    # regression: the default seed used to be overridden with None, so every run was different
    _, a = run_step()
    _, b = run_step()
    _, c = run_step(seed=7)
    assert a == b
    assert a != c


def test_reference_step_scenario_meets_its_documented_performance():
    _, m = run_step()
    d, h = m["depth_step_0.5m_to_2.5m"], m["heading_step_0_to_60deg"]
    assert d["overshoot_pct"] < 1.0 and d["settling_time_s"] < 6.0 and abs(d["steady_state_error"]) < 0.01
    assert h["overshoot_pct"] < 8.0 and h["settling_time_s"] < 10.0 and abs(h["steady_state_error"]) < 1.0
    assert m["peak_roll_pitch_deg"] < 10.0 and m["peak_thruster_cmd_N"] < ThrusterConfig().max_thrust


def test_waypoint_mission_completes_and_tracks_the_path():
    log, _, cte, s = run_mission(CURRENT, GUST)
    assert s["mission_time_s"] < 120.0           # finished long before the 250 s cap
    assert s["cross_track_rmse_m"] < 0.35 and cte.max() < 0.8
    assert np.abs(np.diff(log["ref_depth"])).max() <= 0.5 * 0.02 + 1e-9   # depth reference never steps


def _short_log(seconds=4.0):
    from auv.scenarios import default_depth_filter
    v = SimulatedVehicle(seed=11, eta0=[0, 0, 0.5, 0, 0, 0])
    ref = lambda m: (Reference(depth=1.5, heading=np.radians(40.0), surge=0.3, sway=0.1), False)
    return run(v, VehicleController(), ThrusterConfig(), ref, seconds, depth_filter=default_depth_filter(v))


def test_log_file_round_trips_exactly(tmp_path):
    from auv.logio import columns, read_log, write_log
    log = _short_log()
    write_log(tmp_path / "run.csv", log)
    back = read_log(tmp_path / "run.csv")
    for key in ["t", "dt", "meas_eta", "meas_nu", "ref_depth", "ref_heading", "ref_surge", "ref_sway",
                "tau", "u_cmd", "u_act", "eta", "nu", "depth_raw"]:
        assert np.array_equal(back[key], np.asarray(log[key], float)), key
    assert tmp_path.joinpath("run.csv").read_text().splitlines()[2].split(",") == columns()


def test_a_controller_can_be_replayed_from_the_log_alone(tmp_path):
    # this is what the C++ parity tests rely on: the logged inputs fully determine tau and u_cmd
    from auv.logio import read_log, write_log
    write_log(tmp_path / "run.csv", _short_log())
    log = read_log(tmp_path / "run.csv")
    ctrl, alloc = VehicleController(), ThrusterConfig()
    for i in range(len(log["t"])):
        meas = Measurement(t=log["t"][i], eta=log["meas_eta"][i].copy(), nu=log["meas_nu"][i].copy())
        ref = Reference(depth=log["ref_depth"][i], heading=log["ref_heading"][i],
                        surge=log["ref_surge"][i], sway=log["ref_sway"][i])
        tau = ctrl.update(meas, ref, log["dt"][i])
        assert np.allclose(tau, log["tau"][i], rtol=0, atol=1e-12)
        assert np.allclose(alloc.allocate(tau), log["u_cmd"][i], rtol=0, atol=1e-12)


def test_guidance_can_be_replayed_from_the_log_alone():
    # this is what the C++ guidance parity tests rely on: the logged measurements (with their
    # timestamps) fully determine the references, and `done` is true only on the last row
    from auv.guidance import LOSGuidance
    from auv.scenarios import WAYPOINTS, run_mission
    log, _, _, _ = run_mission((0.0, 0.0, 0.0), 0.0, seed=3)
    guid = LOSGuidance(WAYPOINTS, cruise=0.5, lookahead=2.0)
    n = len(log["t"])
    for i in range(n):
        meas = Measurement(t=log["t"][i], eta=log["meas_eta"][i].copy(), nu=log["meas_nu"][i].copy())
        ref, done = guid.update(meas)
        assert done == (i == n - 1)
        assert (ref.depth, ref.heading, ref.surge, ref.sway) == (
            log["ref_depth"][i], log["ref_heading"][i], log["ref_surge"][i], log["ref_sway"][i])


def test_read_log_rejects_other_versions_and_schemas(tmp_path):
    import pytest
    from auv.logio import read_log, write_log
    write_log(tmp_path / "ok.csv", _short_log(0.2))
    text = (tmp_path / "ok.csv").read_text()
    (tmp_path / "v2.csv").write_text(text.replace("auv-log v1", "auv-log v2", 1))
    (tmp_path / "cols.csv").write_text(text.replace("tau_X", "tau_Fx", 1))
    with pytest.raises(ValueError):
        read_log(tmp_path / "v2.csv")
    with pytest.raises(ValueError):
        read_log(tmp_path / "cols.csv")


def test_guidance_rejects_bad_input():
    import pytest
    with pytest.raises(ValueError, match="at least one"):
        LOSGuidance([])
    with pytest.raises(ValueError, match="waypoint 1"):
        LOSGuidance([(1, 0, 0), (float("nan"), 0, 0)])
    with pytest.raises(ValueError, match="waypoint 0"):
        LOSGuidance([(1, 0)])
    for bad in ({"lookahead": 0.0}, {"lookahead": float("nan")}, {"cruise": -0.1},
                {"max_depth_rate": -0.1}):
        with pytest.raises(ValueError):
            LOSGuidance([(1, 0, 0)], **bad)


def _fly(waypoints, t_max=200.0, seed=7):
    veh = SimulatedVehicle(seed=seed, eta0=[0, 0, 0.5, 0, 0, 0])
    log = run(veh, VehicleController(), ThrusterConfig(), LOSGuidance(waypoints).update, t_max)
    return veh, log


def test_a_leg_that_only_changes_depth_is_flown_without_nan():
    cases = {
        "dive in the middle": [(4, 0, 1.0), (4, 0, 3.0), (4, 4, 3.0)],
        "same waypoint twice": [(4, 0, 1.0), (4, 0, 1.0), (4, 4, 1.0)],
        "first waypoint above the start": [(0, 0, 2.0), (4, 0, 2.0)],
        "mission ends with a dive": [(4, 0, 1.0), (4, 0, 3.0)],
    }
    for name, wps in cases.items():
        veh, log = _fly(wps)
        for key, values in log.items():
            assert np.all(np.isfinite(values)), f"{name}: {key} has NaN or inf"
        assert log["t"][-1] < 199.0, f"{name}: the mission did not finish"
        err_xy = np.linalg.norm(veh.true_eta[:2] - np.array(wps[-1][:2]))
        assert err_xy < 1.0, f"{name}: finished {err_xy:.2f} m from the last waypoint"
    # a final dive is only finished at its depth, not as soon as the vehicle is above the point
    veh, log = _fly([(4, 0, 1.0), (4, 0, 3.0)])
    assert abs(veh.true_eta[2] - 3.0) < 0.6
    assert log["eta"][-1, 2] > 2.4


def test_vertical_leg_holds_heading_and_stops_above_its_point():
    g = LOSGuidance([(4, 0, 3.0), (4, 0, 1.0)])
    g.update(Measurement(0.0, np.array([0, 0, 0.5, 0, 0, 0.0]), np.zeros(6)))
    g.update(Measurement(0.02, np.array([3.7, 0.0, 3.0, 0, 0, 0.0]), np.zeros(6)))   # leg 0 left
    ref, done = g.update(Measurement(0.04, np.array([3.9, 0.1, 3.0, 0, 0, 0.0]), np.zeros(6)))
    assert not done and g.i == 1
    assert ref.surge == 0.0                       # above the point: stop ...
    assert ref.heading == g.last_heading          # ... and keep the heading
    assert 0.5 < ref.depth <= 1.0                 # the depth reference moves toward 1.0 m at the rate limit
    # far from the point it steers straight at it
    g2 = LOSGuidance([(4, 0, 3.0), (4, 0, 1.0)], accept=0.3)
    g2.update(Measurement(0.0, np.array([0, 0, 0.5, 0, 0, 0.0]), np.zeros(6)))
    g2.i = 1
    ref2, _ = g2.update(Measurement(0.02, np.array([4.0, -2.0, 3.0, 0, 0, 0.0]), np.zeros(6)))
    assert abs(ref2.heading - np.pi / 2) < 1e-12 and ref2.surge > 0.0


def _level_meas(roll=0.0, pitch=0.0):
    return Measurement(t=0.0, eta=np.array([0.0, 0.0, 2.0, roll, pitch, 0.0]), nu=np.zeros(6))


def test_attitude_integral_is_off_by_default_and_pushes_against_a_steady_tilt_when_on():
    from auv.controller import Gains
    ref = Reference(depth=2.0, heading=0.0, surge=0.0, sway=0.0)
    pd = VehicleController()
    tau = pd.update(_level_meas(pitch=0.1), ref, 0.01)
    for _ in range(100):
        tau_pd = pd.update(_level_meas(pitch=0.1), ref, 0.01)
    assert abs(tau_pd[4] - tau[4]) < 1e-12  # PD: same torque every step
    pid = VehicleController(Gains(attitude_ki=2.0))
    for _ in range(101):
        tau_pid = pid.update(_level_meas(pitch=0.1), ref, 0.01)
    assert abs(tau_pid[4] - (-4.0 * 0.1 - 2.0 * 0.1 * 0.01 * 101)) < 1e-9
    assert tau_pid[3] == 0.0  # roll is level: its integrator stays at zero


def test_attitude_integral_is_clamped_only_acts_inside_its_zone_and_resets():
    from auv.controller import Gains
    ref = Reference(depth=2.0, heading=0.0, surge=0.0, sway=0.0)
    g = Gains(attitude_ki=50.0)
    inside = VehicleController(g)
    for _ in range(2000):
        tau = inside.update(_level_meas(roll=0.3), ref, 0.01)
    assert abs(tau[3] - (-4.0 * 0.3 - 4.0)) < 1e-9  # clamp reached
    outside = VehicleController(g)
    for _ in range(2000):
        tau = outside.update(_level_meas(roll=-0.5), ref, 0.01)
    assert abs(tau[3] - 4.0 * 0.5) < 1e-12  # beyond 20 deg: no winding
    inside.reset()
    assert np.linalg.norm(inside.update(_level_meas(), ref, 0.01)) == 0.0


def _moving_meas(u, v, w):
    return Measurement(t=0.0, eta=np.array([0.0, 0.0, 2.0, 0.0, 0.0, 0.0]), nu=np.array([u, v, w, 0.0, 0.0, 0.0]))


def test_munk_feedforward_is_off_by_default_and_matches_the_formula_when_on():
    from auv.controller import Gains
    ref = Reference(depth=2.0, heading=0.0, surge=0.5, sway=0.1)
    meas = _moving_meas(0.5, 0.1, 0.15)
    off = VehicleController().update(meas, ref, 0.02)
    on = VehicleController(Gains(munk_added=(5.5, 12.7, 14.57))).update(meas, ref, 0.02)
    assert np.array_equal(on[[0, 1, 2, 5]], off[[0, 1, 2, 5]])  # only roll and pitch change
    assert off[3] == 0.0 and off[4] == 0.0
    assert abs(on[3] - 0.1 * 0.15 * (14.57 - 12.7)) < 1e-12
    assert abs(on[4] - 0.5 * 0.15 * (5.5 - 14.57)) < 1e-12


def test_munk_feedforward_cancels_the_vehicles_own_coupling_term():
    """The plant's C(nu) torque for pure translation is v x (M v); the feedforward must equal it (sign included)."""
    from auv.controller import Gains
    p = VehicleParams()
    v = np.array([0.5, -0.2, 0.15])
    Mv = p.mass_diag()[:3] * v
    coupling = np.cross(v, Mv)  # the roll, pitch, yaw torque that the vehicle's dynamics subtract
    c = VehicleController(Gains(munk_added=p.added[:3]))
    tau = c.update(_moving_meas(*v), Reference(depth=2.0, heading=0.0, surge=v[0], sway=v[1]), 0.02)
    assert abs(tau[3] - coupling[0]) < 1e-12 and abs(tau[4] - coupling[1]) < 1e-12


def test_munk_feedforward_is_clamped_and_its_parameters_are_checked():
    import pytest
    from auv.controller import Gains
    ref = Reference(depth=2.0, heading=0.0, surge=0.0, sway=0.0)
    c = VehicleController(Gains(munk_added=(5.5, 12.7, 14.57), munk_limit=0.3))
    tau = c.update(_moving_meas(1.0, 0.0, 1.0), ref, 0.02)  # formula would give -9.07 N m
    assert tau[4] == -0.3
    for bad in (dict(munk_limit=-1.0), dict(munk_limit=float("nan")), dict(munk_added=(1.0, 2.0)),
                dict(munk_added=(1.0, float("nan"), 3.0))):
        with pytest.raises(ValueError):
            VehicleController(Gains(**bad))
