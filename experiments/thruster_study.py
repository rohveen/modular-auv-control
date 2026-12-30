"""How much do realistic thruster imperfections matter? Sensitivity to dead zone, breakout, asymmetric
limits and lag, with the controller and allocator unchanged (they assume ideal, symmetric +-40 N thrusters).

Conditions (plant only):
  ideal            no dead zone, symmetric +-40 N
  dead zone        2.5 N dead zone (6.25 % of the 40 N full scale, the Blue Robotics ESC dead band of 1475-1525 us
                   out of +-400 us), no breakout
  T200-like 16 V   dead zone 2.5 N, breakout 0.15 N (about 0.015 kgf), limits 51.5 N forward / 40.2 N reverse
  T200-like 12 V   same, limits 36.4 N forward / 28.6 N reverse (3.71 / 2.92 kgf), so full-scale commands are clipped
The T200 numbers are datasheet figures quoted on vendor pages, not a fit to the raw data (see docs/thruster_model.md).
The lag (0.15 s) is an assumption: every condition is run at 0.10, 0.15 and 0.30 s.

Pass bar, written before the first run. A cell (condition x lag, 10 seeds) passes if, on all seeds:
  1. the mission finishes (before the 250 s limit) and the maximum cross-track error is at most 1.0 m (ideal nominal: 0.46 m);
  2. peak roll/pitch is at most 15 deg in the step and mission runs;
  3. the depth step ends within 0.05 m of its reference (mean over the last 5 s);
  4. roll and pitch peak-to-peak over the last 5 s of the step run is at most 1.0 deg (a limit-cycle check);
  5. the heading overshoot is at most 3 points above the ideal thrusters' at the same lag.

    python experiments/thruster_study.py
"""
import json
import sys
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

import numpy as np

from auv.scenarios import CURRENT, GUST, run_mission, run_step
from auv.thrusters import ThrusterConfig

RESULTS = Path(__file__).resolve().parent.parent / "results"
LAGS = [0.10, 0.15, 0.30]
SEEDS = list(range(10))
CONDITIONS = {
    "ideal": dict(),
    "dead zone 2.5 N": dict(dead_zone=2.5),
    "T200-like 16 V": dict(dead_zone=2.5, breakout=0.15, max_forward=51.5, max_reverse=40.2),
    "T200-like 12 V": dict(dead_zone=2.5, breakout=0.15, max_forward=36.4, max_reverse=28.6),
}


def one(args):
    cond, lag, seed = args
    cfg = ThrusterConfig(time_constant=lag, **CONDITIONS[cond])
    slog, sm = run_step(seed=seed, thrusters=cfg)
    mlog, _, cte, ms = run_mission(CURRENT, GUST, seed=seed, thrusters=cfg)
    t = slog["t"]
    last = t > t[-1] - 5.0
    ref = slog["ref_depth"]
    tilt = lambda log: float(np.degrees(np.max(np.abs(log["eta"][:, 3:5]))))
    return {
        "finished": bool(mlog["t"][-1] < 249.0),
        "cte_max_m": float(cte.max()), "cte_rmse_m": ms["cross_track_rmse_m"],
        "tilt_deg": max(tilt(slog), tilt(mlog)),
        "depth_err_m": float(np.mean(np.abs(slog["eta"][last, 2] - ref[last]))),
        "ptp_deg": float(np.degrees(np.max(np.ptp(slog["eta"][last][:, 3:5], axis=0)))),
        "heading_overshoot_pct": sm["heading_step_0_to_60deg"]["overshoot_pct"],
        "peak_cmd_N": sm["peak_thruster_cmd_N"],
    }


def study():
    jobs = [(c, lag, s) for c in CONDITIONS for lag in LAGS for s in SEEDS]
    with ProcessPoolExecutor(max_workers=2) as ex:
        runs = list(ex.map(one, jobs, chunksize=5))
    out = {}
    for (c, lag, s), r in zip(jobs, runs):
        out.setdefault(c, {}).setdefault(f"{lag:g}", []).append(r)
    res = {}
    for c, by_lag in out.items():
        for lag, rs in by_lag.items():
            col = lambda k: [r[k] for r in rs]
            ideal = np.mean([r["heading_overshoot_pct"] for r in out["ideal"][lag]])
            cell = {
                "finished_all": all(col("finished")), "cte_max_m": max(col("cte_max_m")),
                "cte_rmse_m": float(np.mean(col("cte_rmse_m"))), "tilt_deg": max(col("tilt_deg")),
                "depth_err_m": max(col("depth_err_m")), "ptp_deg": max(col("ptp_deg")),
                "heading_overshoot_pct": float(np.mean(col("heading_overshoot_pct"))),
                "peak_cmd_N": max(col("peak_cmd_N")),
            }
            cell["passes"] = bool(cell["finished_all"] and cell["cte_max_m"] <= 1.0 and cell["tilt_deg"] <= 15.0 and
                                  cell["depth_err_m"] <= 0.05 and cell["ptp_deg"] <= 1.0 and
                                  cell["heading_overshoot_pct"] <= ideal + 3.0)
            res[f"{c} | lag {lag}"] = cell
    return res


if __name__ == "__main__":
    res = study()
    (RESULTS / "thruster_study.json").write_text(json.dumps(res, indent=1))
    print(f"{'cell':32s} {'done':>5s} {'cte max':>8s} {'cte rms':>8s} {'tilt':>6s} {'z err':>7s} {'ptp':>6s} {'hdg ovs':>8s} pass")
    for k, r in res.items():
        print(f"{k:32s} {str(r['finished_all']):>5s} {r['cte_max_m']:8.3f} {r['cte_rmse_m']:8.3f} {r['tilt_deg']:6.1f} "
              f"{r['depth_err_m']:7.3f} {r['ptp_deg']:6.2f} {r['heading_overshoot_pct']:8.2f} {r['passes']}")
