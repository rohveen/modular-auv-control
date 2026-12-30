"""Can the roll/pitch integral handle a thruster dead zone cleanly? PD against PID at several dead-zone sizes.

Context (docs/thruster_model.md): a dead zone makes the PD attitude loop blind to small torques, and exploratory runs
suggested that the integral term fixes it. This is the pre-registered check. Candidates (kp, kd, ki):
  default PD (4, 1.5, 0); PID (4, 1.5, 6); PID (8, 2.1, 6); PID (8, 2.1, 12).
Dead zones: 0 (regression check), 0.5, 1.0 and 2.5 N (plant only; the controller and allocator are unchanged).
10 seeds of the step and mission runs per cell, thruster lag 0.15 s.

Bar, written before the first run. A candidate handles dead zone d cleanly if, on all seeds:
  1. peak roll/pitch is at most 15 deg in the step and in the mission runs;
  2. nothing else regresses: mission maximum cross-track error at most 1.0 m, depth error at the end of the step at most
     0.05 m, heading overshoot at most 3 points above the default PD with no dead zone (5.3 %);
  3. no limit cycle: roll and pitch peak-to-peak over the last 5 s of the step run at most 1.0 deg;
  4. it settles after a release from 10 deg of pitch (12 s, no noise, the same dead zone): the largest |pitch| in the last
     3 s is at most 0.5 deg with the lag at 0.15 s and at most 1.0 deg with the lag at 0.30 s.
A candidate is acceptable if it handles all of 0, 0.5, 1.0 and 2.5 N. If no PID candidate does, plant-side integral action
is not enough and the next step is dead-zone compensation in the allocator (which touches the C++ parity layer).

    python experiments/deadzone_attitude_study.py
"""
import json
import sys
from concurrent.futures import ProcessPoolExecutor
from dataclasses import replace
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

import numpy as np

from auv.controller import Gains, VehicleController
from auv.interfaces import Reference
from auv.scenarios import CURRENT, GUST, run_mission, run_step
from auv.sim import run
from auv.thrusters import ThrusterConfig
from auv.vehicle import SimulatedVehicle

RESULTS = Path(__file__).resolve().parent.parent / "results"
CANDIDATES = {"default PD 4/1.5": (4.0, 1.5, 0.0), "PID 4/1.5 ki 6": (4.0, 1.5, 6.0),
              "PID 8/2.1 ki 6": (8.0, 2.1, 6.0), "PID 8/2.1 ki 12": (8.0, 2.1, 12.0)}
DEAD_ZONES = [0.0, 0.5, 1.0, 2.5]
SEEDS = list(range(10))
HEADING_OVERSHOOT_LIMIT = 5.3 + 3.0  # default PD, ideal thrusters, plus the allowed 3 points


def gains(att):
    return Gains(attitude=(att[0], att[1]), attitude_ki=att[2])


def one(args):
    name, dz, seed = args
    cfg = ThrusterConfig(dead_zone=dz)
    g = gains(CANDIDATES[name])
    slog, sm = run_step(seed=seed, gains=g, thrusters=cfg)
    mlog, _, cte, _ = run_mission(CURRENT, GUST, seed=seed, gains=g, thrusters=cfg)
    t = slog["t"]
    last = t > t[-1] - 5.0
    tilt = lambda log: float(np.degrees(np.max(np.abs(log["eta"][:, 3:5]))))
    return {"tilt_deg": max(tilt(slog), tilt(mlog)), "cte_max_m": float(cte.max()),
            "depth_err_m": float(np.mean(np.abs(slog["eta"][last, 2] - slog["ref_depth"][last]))),
            "ptp_deg": float(np.degrees(np.max(np.ptp(slog["eta"][last][:, 3:5], axis=0)))),
            "heading_overshoot_pct": sm["heading_step_0_to_60deg"]["overshoot_pct"]}


def release(name, dz, lag, T=12.0):
    cfg = replace(ThrusterConfig(dead_zone=dz), time_constant=lag)
    veh = SimulatedVehicle(noise=False, seed=3, eta0=[0, 0, 1.0, 0, np.radians(10), 0], thrusters=cfg)
    log = run(veh, VehicleController(gains(CANDIDATES[name])), ThrusterConfig(),
              lambda m: (Reference(depth=1.0, heading=0.0), False), T)
    return float(np.degrees(np.abs(log["eta"][log["t"] > T - 3.0, 4]).max()))


def rel_job(args):
    return release(*args)


def study():
    cells = [(n, d) for n in CANDIDATES for d in DEAD_ZONES]
    with ProcessPoolExecutor(max_workers=2) as ex:
        runs = list(ex.map(one, [(n, d, s) for n, d in cells for s in SEEDS], chunksize=5))
        rels = list(ex.map(rel_job, [(n, d, lag) for n, d in cells for lag in (0.15, 0.30)]))
    res = {}
    for i, (n, d) in enumerate(cells):
        rs = runs[i * len(SEEDS):(i + 1) * len(SEEDS)]
        col = lambda k: [r[k] for r in rs]
        c = {"tilt_deg": max(col("tilt_deg")), "cte_max_m": max(col("cte_max_m")), "depth_err_m": max(col("depth_err_m")),
             "ptp_deg": max(col("ptp_deg")), "heading_overshoot_pct": max(col("heading_overshoot_pct")),
             "release_late_deg": rels[2 * i], "release_late_double_lag_deg": rels[2 * i + 1]}
        c["clean"] = bool(c["tilt_deg"] <= 15.0 and c["cte_max_m"] <= 1.0 and c["depth_err_m"] <= 0.05 and
                          c["heading_overshoot_pct"] <= HEADING_OVERSHOOT_LIMIT and c["ptp_deg"] <= 1.0 and
                          c["release_late_deg"] <= 0.5 and c["release_late_double_lag_deg"] <= 1.0)
        res[f"{n} | dz {d:g}"] = c
    for n in CANDIDATES:
        res[f"{n} | ALL"] = {"clean": all(res[f"{n} | dz {d:g}"]["clean"] for d in DEAD_ZONES)}
    return res


if __name__ == "__main__":
    res = study()
    (RESULTS / "deadzone_attitude_study.json").write_text(json.dumps(res, indent=1))
    print(f"{'cell':28s} {'tilt':>6s} {'cte max':>8s} {'z err':>7s} {'ptp':>6s} {'hdg ovs':>8s} {'rel':>6s} {'rel2x':>6s} clean")
    for k, r in res.items():
        if "tilt_deg" in r:
            print(f"{k:28s} {r['tilt_deg']:6.1f} {r['cte_max_m']:8.3f} {r['depth_err_m']:7.3f} {r['ptp_deg']:6.2f} "
                  f"{r['heading_overshoot_pct']:8.2f} {r['release_late_deg']:6.2f} {r['release_late_double_lag_deg']:6.2f} {r['clean']}")
        else:
            print(f"{k:28s} acceptable at every dead zone: {r['clean']}")
