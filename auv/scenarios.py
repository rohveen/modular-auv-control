"""Reference scenarios, shared by run_demo.py, the tests and the experiments.

No plotting and no file output here: each function builds the vehicle and controller, runs
the closed loop and returns the log plus metrics, so a scenario is defined in exactly one place.
"""
import numpy as np

from .backends import make_allocator, make_controller, make_guidance
from .estimator import DepthKalmanFilter
from .interfaces import Reference
from .sim import cross_track_error, run, step_metrics
from .vehicle import SimulatedVehicle

CURRENT = (0.15, -0.10, 0.0)   # m/s, world frame (~0.18 m/s)
GUST = 0.05
STEP_SEED = 1                  # default noise seeds, so a plain `python run_demo.py` is reproducible
MISSION_SEEDS = {"current": 2, "still": 3}
WAYPOINTS = [(8, 0, 2.0), (8, 8, 2.0), (0, 8, 3.0), (0, 0, 3.0)]
DEPTH_FILTER_Q = 0.03          # see auv/estimator.py for how this was chosen

STEP = {"z0": 0.5, "z1": 2.5, "psi1": np.radians(60.0), "t_step": 1.0}


def default_depth_filter(vehicle):
    """Kalman filter whose measurement noise is the simulator's real depth noise."""
    return DepthKalmanFilter(q=DEPTH_FILTER_Q, r=vehicle.sigma[2] ** 2)


def no_depth_filter(vehicle):
    return None


def _health(fault_knowledge):
    """What the allocator is told about the thrusters: "none" (nothing, the original behaviour) or "oracle" (the injected
    faults, known exactly and from the moment they start: the best any fault detector could do)."""
    if fault_knowledge == "none":
        return None
    if fault_knowledge == "oracle":
        return lambda veh: veh.fault_effectiveness()
    raise ValueError("fault_knowledge must be 'none' or 'oracle'")


def run_step(noise=True, seed=None, gains=None, depth_filter=default_depth_filter, depth_sigma=None,
             backend="python", params=None, thrust_gain=1.0, thrusters=None, estimator=None, faults=(),
             fault_knowledge="none"):
    """0.5 -> 2.5 m depth step and 0 -> 60 deg heading step at t = 1 s, with current and gusts.

    depth_filter is a function vehicle -> filter (or None for raw depth), so the filter can see
    the vehicle's noise settings. depth_sigma overrides the simulator's depth noise [m].
    backend is "python" or "cpp" (see auv/backends.py): which controller and allocator run.
    params (VehicleParams), thrust_gain and thrusters (a ThrusterConfig for the simulated vehicle only:
    time constant, dead zone, breakout, forward/reverse limits) change the plant but not the controller,
    which is how model error is studied (experiments/model_uncertainty.py).
    estimator is a function vehicle -> RelativeVelocityEstimator (or None), like depth_filter.
    faults: tuples (time, thruster index, gain) injected into the simulated vehicle (gain 0 = dead); fault_knowledge: "none"
    (the allocator is not told) or "oracle" (told exactly, from the moment the fault starts).
    Returns (log, metrics).
    """
    z0, z1, psi1, t_step = STEP["z0"], STEP["z1"], STEP["psi1"], STEP["t_step"]
    veh = SimulatedVehicle(current=CURRENT, gust_amp=GUST, noise=noise,
                           seed=STEP_SEED if seed is None else seed,
                           eta0=[0, 0, z0, 0, 0, 0], params=params, thrust_gain=thrust_gain, thrusters=thrusters, faults=faults)
    if depth_sigma is not None:
        veh.sigma[2] = depth_sigma

    def ref_fn(m):
        on = m.t >= t_step
        return Reference(depth=z1 if on else z0, heading=psi1 if on else 0.0), False

    log = run(veh, make_controller(backend, gains), make_allocator(backend), ref_fn, 40.0,
              depth_filter=depth_filter(veh), estimator=None if estimator is None else estimator(veh), health=_health(fault_knowledge))
    t = log["t"]
    heading_deg = np.degrees(np.unwrap(log["eta"][:, 5]))
    metrics = {
        "depth_step_0.5m_to_2.5m": step_metrics(t, log["eta"][:, 2], z0, z1, t_step),
        "heading_step_0_to_60deg": step_metrics(t, heading_deg, 0.0, 60.0, t_step),
        "peak_roll_pitch_deg": float(np.degrees(np.max(np.abs(log["eta"][:, 3:5])))),
        "peak_thruster_cmd_N": float(np.max(np.abs(log["u_cmd"]))),
    }
    return log, metrics


def run_mission(current, gust, noise=True, seed=2, gains=None, depth_filter=default_depth_filter,
                backend="python", params=None, thrust_gain=1.0, thrusters=None, estimator=None, faults=(),
                    fault_knowledge="none"):
    """Four-waypoint LOS mission. Returns (log, path, cross_track_error, summary)."""
    veh = SimulatedVehicle(current=current, gust_amp=gust, seed=seed, noise=noise,
                           eta0=[0, 0, 0.5, 0, 0, 0], params=params, thrust_gain=thrust_gain, thrusters=thrusters, faults=faults)
    guid = make_guidance(backend, WAYPOINTS, cruise=0.5, lookahead=2.0)
    log = run(veh, make_controller(backend, gains), make_allocator(backend), guid.update, 250.0,
              depth_filter=depth_filter(veh), estimator=None if estimator is None else estimator(veh), health=_health(fault_knowledge))
    cte = cross_track_error(log["eta"][:, :2], guid.path[:, :2])
    summary = {
        "mission_time_s": float(log["t"][-1]),
        "cross_track_rmse_m": float(np.sqrt(np.mean(cte ** 2))),
        "cross_track_max_m": float(cte.max()),
        "depth_rmse_vs_ref_m": float(np.sqrt(np.mean((log["eta"][:, 2] - log["ref_depth"]) ** 2))),
    }
    return log, guid.path, cte, summary
