"""Closed-loop runner and performance metrics. Works with any VehicleInterface."""
import numpy as np


def run(vehicle, controller, allocator, ref_fn, t_max, depth_filter=None, estimator=None, health=None):
    """ref_fn(measurement) -> (Reference, done). Returns a dict of logged arrays.

    "eta"/"nu" are the true simulator states. "depth_raw" is the measured depth and
    "depth_est" is the depth the controller used (the filter output, or the raw
    measurement when no filter is given). "meas_eta"/"meas_nu"/"ref_*"/"dt" are the exact
    inputs of one controller step and "tau"/"u_cmd" its outputs, so a controller can be
    replayed from the log alone (see docs/log_format.md and auv/logio.py).
    health (optional, a function vehicle -> per-thruster effectiveness, or None) is what the allocator is told about the
    thrusters each step (0 = failed); it is logged as "effectiveness" (an extra array, not in the auv-log v1 file).
    estimator (optional, auv.current_estimator.RelativeVelocityEstimator) fills meas.v_rel; its outputs are logged as
    "v_rel_est" and "vc_est" (extra arrays, not part of the auv-log v1 file).
    """
    log = {k: [] for k in ["t", "dt", "eta", "nu", "meas_eta", "meas_nu",
                           "ref_depth", "ref_heading", "ref_surge", "ref_sway",
                           "tau", "u_cmd", "u_act", "depth_raw", "depth_est"]}
    if estimator is not None:
        log["v_rel_est"], log["vc_est"] = [], []
    if health is not None:
        log["effectiveness"] = []
    u = None  # thruster command of the previous step (none before the first)
    dt = vehicle.dt
    while vehicle.t < t_max:
        meas = vehicle.read_state()
        log["depth_raw"].append(meas.eta[2])
        if depth_filter is not None:
            meas.eta[2] = depth_filter.update(meas.eta[2], dt)
        log["depth_est"].append(meas.eta[2])  # what the controller actually sees
        if estimator is not None:
            meas.v_rel = estimator.update(meas, u, dt)
            log["v_rel_est"].append(meas.v_rel.copy())
            log["vc_est"].append(estimator.current)
        log["meas_eta"].append(meas.eta.copy())
        log["meas_nu"].append(meas.nu.copy())
        ref, done = ref_fn(meas)
        tau = controller.update(meas, ref, dt)
        if health is None:
            u = allocator.allocate(tau)
        else:
            eff = health(vehicle)
            log["effectiveness"].append(np.array(eff, float))
            u = allocator.allocate(tau, eff)
        vehicle.send_thrust(u)
        log["t"].append(vehicle.t)
        log["dt"].append(dt)
        log["eta"].append(vehicle.true_eta)
        log["nu"].append(vehicle.true_nu)
        log["ref_depth"].append(ref.depth)
        log["ref_heading"].append(ref.heading)
        log["ref_surge"].append(ref.surge)
        log["ref_sway"].append(ref.sway)
        log["tau"].append(tau)
        log["u_cmd"].append(u)
        log["u_act"].append(vehicle.true_thrust)
        if done:
            break
        vehicle.advance()
    return {k: np.array(v) for k, v in log.items()}


def step_metrics(t, y, y0, y_final, t_step):
    """Rise time (10-90%), overshoot %, 2% settling time, steady-state error."""
    m = t >= t_step
    tt, yy = t[m] - t_step, y[m]
    norm = (yy - y0) / (y_final - y0)
    t10 = tt[np.argmax(norm >= 0.1)]
    t90 = tt[np.argmax(norm >= 0.9)]
    outside = np.where(np.abs(norm - 1.0) > 0.02)[0]
    settle = tt[min(outside[-1] + 1, len(tt) - 1)] if len(outside) else 0.0
    tail = tt >= tt[-1] - 5.0
    return {
        "rise_time_s": float(t90 - t10),
        "overshoot_pct": float(max(0.0, norm.max() - 1.0) * 100.0),
        "settling_time_s": float(settle),
        "steady_state_error": float(np.mean(y_final - yy[tail])),
    }


def cross_track_error(xy, path_xy):
    """Distance from each (x, y) sample to the nearest segment of the polyline path."""
    out = np.full(len(xy), np.inf)
    for a, b in zip(path_xy[:-1], path_xy[1:]):
        ab = b - a
        s = np.clip(((xy - a) @ ab) / (ab @ ab), 0.0, 1.0)
        proj = a + s[:, None] * ab
        out = np.minimum(out, np.linalg.norm(xy - proj, axis=1))
    return out
