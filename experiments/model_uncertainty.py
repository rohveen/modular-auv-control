"""How much model error can the controller take? One-at-a-time sweeps plus a Monte Carlo draw.

The controller and the guidance keep their default gains and never see the changes; only the
simulated vehicle is perturbed (mass, added mass, drag, thruster gain, net buoyancy and the
centre-of-buoyancy offset). Every case runs the standard depth/heading step and the standard
four-waypoint mission with current and gusts, over many noise seeds.

    python experiments/model_uncertainty.py                  # full study, writes results/model_uncertainty.json and two figures
    python experiments/model_uncertainty.py --seeds 5 --draws 20 --workers 2
    python experiments/model_uncertainty.py --plot-only      # redraw the figure from the saved json

Pass criteria, written down before running the study. They are my choice, not a requirement of any
vehicle: the mission completes, the maximum cross-track error stays under 1 m (the guidance's own
waypoint switching radius), the peak roll/pitch stays under 15 deg, the depth step overshoots by
under 10 % and settles within 5 cm of its target.
"""
import argparse
import json
import sys
import time
from concurrent.futures import ProcessPoolExecutor
from dataclasses import replace
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

import numpy as np

from auv.controller import Gains
from auv.scenarios import CURRENT, GUST, run_mission, run_step
from auv.vehicle import VehicleParams

RESULTS = Path(__file__).resolve().parent.parent / "results"

# factor -> (description, unit, levels). Levels are percent changes, newtons or centimetres.
FACTORS = {
    "mass": ("inertial mass and inertia (weight unchanged)", "%", [-30, -15, 15, 30]),
    "added_mass": ("added mass", "%", [-30, -15, 15, 30]),
    "drag": ("linear and quadratic drag", "%", [-30, -15, 15, 30]),
    "thrust_gain": ("thrust of every thruster", "%", [-30, -15, 15, 30]),
    "net_buoyancy": ("net buoyancy (nominal +2 N)", "N", [-4, -2, 2, 4]),
    "cb_offset_x": ("centre of buoyancy ahead of the centre of gravity", "cm", [-3, -1.5, 1.5, 3]),
    "cb_offset_y": ("centre of buoyancy to starboard of the centre of gravity", "cm", [-3, -1.5, 1.5, 3]),
}

# Monte Carlo: every parameter drawn independently and uniformly from +-range
MC_RANGES = {"mass": 20.0, "added_mass": 30.0, "drag": 30.0, "net_buoyancy": 3.0,
             "cb_offset_x": 2.0, "cb_offset_y": 2.0}
MC_THRUSTER_GAIN = (0.85, 1.15)     # drawn separately for each of the 8 thrusters

LIMITS = {"cross_track_max_m": 1.0, "tilt_deg": 15.0, "depth_overshoot_pct": 10.0, "depth_sse_m": 0.05}
METRICS = ["cross_track_rmse_m", "cross_track_max_m", "depth_rmse_m", "tilt_deg", "depth_overshoot_pct",
           "depth_sse_m", "heading_overshoot_pct", "peak_thruster_N", "mission_time_s"]


def make_vehicle(values):
    """values: factor -> level (percent, N or cm; see FACTORS). Returns (VehicleParams, thrust_gain)."""
    p = VehicleParams()
    gain = np.ones(8)
    for name, v in values.items():
        if name == "mass":
            k = 1.0 + v / 100.0
            p = replace(p, m=p.m * k, inertia=tuple(i * k for i in p.inertia))
        elif name == "added_mass":
            p = replace(p, added=tuple(a * (1.0 + v / 100.0) for a in p.added))
        elif name == "drag":
            k = 1.0 + v / 100.0
            p = replace(p, lin_damp=tuple(d * k for d in p.lin_damp), quad_damp=tuple(d * k for d in p.quad_damp))
        elif name in ("added_surge", "added_heave"):   # one axis of the added mass only (percent)
            i = 0 if name == "added_surge" else 2
            a = list(p.added)
            a[i] *= 1.0 + v / 100.0
            p = replace(p, added=tuple(a))
        elif name == "thrust_gain":
            gain = gain * (1.0 + v / 100.0)
        elif name == "thrust_gain_each":
            gain = gain * np.asarray(v, float)
        elif name == "net_buoyancy":
            p = replace(p, B=p.B + v)
        elif name == "cb_offset_x":
            p = replace(p, r_b=(v / 100.0, p.r_b[1], p.r_b[2]))
        elif name == "cb_offset_y":
            p = replace(p, r_b=(p.r_b[0], v / 100.0, p.r_b[2]))
        else:
            raise KeyError(name)
    return p, gain


def evaluate(values, seed, attitude=None, gains=None, thrusters=None, estimator=None, faults=(), step_faults=None,
             fault_knowledge="none"):
    """One perturbed vehicle, one noise seed: the step and the mission. Returns metrics and pass.

    attitude: optional (kp, kd) or (kp, kd, ki) for the roll/pitch loop; None keeps the default gains.
    gains: a full Gains object instead (overrides attitude); thrusters: a ThrusterConfig for the simulated vehicle only;
    estimator: a function vehicle -> RelativeVelocityEstimator.
    faults / step_faults: thruster faults (time, index, gain) for the mission and for the step run (default: the same list);
    fault_knowledge: "none" or "oracle" (see auv.scenarios)."""
    params, gain = make_vehicle(values)
    if gains is None and attitude is not None:
        gains = Gains(attitude=tuple(attitude[:2]), attitude_ki=attitude[2] if len(attitude) > 2 else 0.0)
    slog, sm = run_step(seed=seed, params=params, thrust_gain=gain, gains=gains, thrusters=thrusters,
                    estimator=estimator, faults=faults if step_faults is None else step_faults,
                    fault_knowledge=fault_knowledge)
    mlog, _, cte, ms = run_mission(CURRENT, GUST, seed=seed, params=params, thrust_gain=gain, gains=gains,
                                   thrusters=thrusters, estimator=estimator, faults=faults,
                                   fault_knowledge=fault_knowledge)
    depth = sm["depth_step_0.5m_to_2.5m"]
    m = {
        "cross_track_rmse_m": ms["cross_track_rmse_m"],
        "cross_track_max_m": ms["cross_track_max_m"],
        "depth_rmse_m": ms["depth_rmse_vs_ref_m"],
        "tilt_deg": float(np.degrees(max(np.max(np.abs(mlog["eta"][:, 3:5])), np.max(np.abs(slog["eta"][:, 3:5]))))),
        "depth_overshoot_pct": depth["overshoot_pct"],
        "depth_sse_m": abs(depth["steady_state_error"]),
        "heading_overshoot_pct": sm["heading_step_0_to_60deg"]["overshoot_pct"],
        "heading_settling_s": sm["heading_step_0_to_60deg"]["settling_time_s"],   # not in METRICS: used by attitude_study.py
        "peak_thruster_N": max(sm["peak_thruster_cmd_N"], float(np.max(np.abs(mlog["u_cmd"])))),
        "mission_time_s": ms["mission_time_s"],
        "mean_du": float(np.mean(np.abs(np.diff(mlog["u_cmd"], axis=0)))),   # thruster activity; not in METRICS
    }
    m["completed"] = bool(m["mission_time_s"] < 249.0)
    m["pass"] = bool(m["completed"] and all(m[k] < v for k, v in LIMITS.items()))
    return m


def job(args):
    values, seed, attitude = args
    return evaluate(values, seed, attitude)


def aggregate(runs):
    out = {"n": len(runs), "pass_rate": float(np.mean([r["pass"] for r in runs])),
           "completed_rate": float(np.mean([r["completed"] for r in runs]))}
    for k in METRICS:
        v = np.array([r[k] for r in runs], float)
        out[k] = {"mean": float(v.mean()), "std": float(v.std()), "min": float(v.min()), "max": float(v.max())}
    return out


def spearman(x, y):
    rx, ry = np.argsort(np.argsort(x)), np.argsort(np.argsort(y))
    return float(np.corrcoef(rx, ry)[0, 1])


def draw_mc(rng):
    d = {k: float(rng.uniform(-r, r)) for k, r in MC_RANGES.items()}
    d["thrust_gain_each"] = [float(g) for g in rng.uniform(*MC_THRUSTER_GAIN, size=8)]
    return d


def run_study(factors=None, levels=None, seeds=20, draws=100, workers=2, mc_seed=0, log=print, attitude=None):
    factors = list(FACTORS) if factors is None else factors
    levels = levels or {}
    sweep_jobs = [({}, s, attitude) for s in range(seeds)]       # nominal vehicle
    keys = [("nominal", 0)]
    for f in factors:
        for lv in levels.get(f, FACTORS[f][2]):
            sweep_jobs += [({f: lv}, s, attitude) for s in range(seeds)]
            keys.append((f, lv))
    rng = np.random.default_rng(mc_seed)
    mc_draws = [draw_mc(rng) for _ in range(draws)]
    mc_jobs = [(d, i, attitude) for i, d in enumerate(mc_draws)]
    t0 = time.time()
    with ProcessPoolExecutor(max_workers=workers) as ex:
        log(f"{len(sweep_jobs)} sweep runs and {len(mc_jobs)} Monte Carlo runs on {workers} workers ...")
        sweep = list(ex.map(job, sweep_jobs, chunksize=4))
        mc = list(ex.map(job, mc_jobs, chunksize=4)) if mc_jobs else []
    log(f"done in {time.time() - t0:.0f} s")
    res = {"config": {"seeds": seeds, "draws": draws, "mc_seed": mc_seed, "limits": LIMITS,
                      "mc_ranges": MC_RANGES, "mc_thruster_gain": MC_THRUSTER_GAIN,
                      "factors": {f: {"description": FACTORS[f][0], "unit": FACTORS[f][1]} for f in factors}},
           "nominal": aggregate(sweep[:seeds]), "sweeps": {}}
    i = seeds
    for f, lv in keys[1:]:
        res["sweeps"].setdefault(f, {})[str(lv)] = aggregate(sweep[i:i + seeds])
        i += seeds
    if mc:
        names = list(MC_RANGES) + ["thrust_gain_spread"]
        cols = {k: np.array([d[k] for d in mc_draws]) for k in MC_RANGES}
        cols["thrust_gain_spread"] = np.array([np.std(d["thrust_gain_each"]) for d in mc_draws])
        res["monte_carlo"] = {
            "summary": aggregate(mc),
            "spearman_with_cross_track_max": {k: spearman(cols[k], [r["cross_track_max_m"] for r in mc]) for k in names},
            "runs": [{"parameters": d, **r} for d, r in zip(mc_draws, mc)],
        }
    return res


SHORT = {"mass": "mass and inertia", "added_mass": "added mass", "drag": "drag",
         "thrust_gain": "thrust of all thrusters", "net_buoyancy": "net buoyancy (nominal +2 N)",
         "cb_offset_x": "centre of buoyancy ahead of CG", "cb_offset_y": "centre of buoyancy starboard of CG"}


def plot_metric(res, path, metric, ylabel, title):
    """One panel per swept factor (mean and min..max over the seeds) plus the Monte Carlo histogram."""
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    ink, grid, blue, grey = "#1c2430", "#d9dee5", "#1f6fb2", "#8a94a3"
    plt.rcParams.update({"font.size": 9, "axes.edgecolor": grid, "axes.labelcolor": ink, "text.color": ink,
                         "xtick.color": ink, "ytick.color": ink})
    sweeps = res["sweeps"]
    fig, axes = plt.subplots(2, 4, figsize=(13, 6.2), constrained_layout=True)
    limit = res["config"]["limits"][metric]
    nom = res["nominal"][metric]["mean"]
    top = limit * 1.2
    for f, by_level in sweeps.items():
        top = max(top, max(v[metric]["max"] for v in by_level.values()) * 1.1)
    for ax, (f, by_level) in zip(axes.flat, sweeps.items()):
        unit = res["config"]["factors"][f]["unit"]
        agg = {float(k): v for k, v in by_level.items()}
        agg[0.0] = res["nominal"]
        xs = sorted(agg)
        mean = np.array([agg[x][metric]["mean"] for x in xs])
        lo = np.array([agg[x][metric]["min"] for x in xs])
        hi = np.array([agg[x][metric]["max"] for x in xs])
        ax.fill_between(xs, lo, hi, color=blue, alpha=0.18, linewidth=0)
        ax.plot(xs, mean, color=blue, linewidth=2, marker="o", markersize=5)
        ax.axhline(limit, color=grey, linestyle="--", linewidth=1)
        ax.set_title(SHORT.get(f, f), fontsize=9, loc="left")
        ax.set_xlabel(f"change [{unit}]")
        ax.set_ylim(0, top)
        ax.grid(color=grid, linewidth=0.6)
        for sp in ("top", "right"):
            ax.spines[sp].set_visible(False)
    axes[0, 0].set_ylabel(ylabel)
    axes[1, 0].set_ylabel(ylabel)
    ax = axes.flat[len(sweeps)]
    if "monte_carlo" in res:
        v = np.array([r[metric] for r in res["monte_carlo"]["runs"]])
        ax.hist(v, bins=20, color=blue, alpha=0.85, edgecolor="white", linewidth=0.8)
        ax.axvline(limit, color=grey, linestyle="--", linewidth=1)
        ax.set_title(f"all at once: {len(v)} draws, {np.mean(v < limit) * 100:.0f}% under the limit", fontsize=9, loc="left")
        ax.set_xlabel(ylabel)
        ax.set_ylabel("runs")
        for sp in ("top", "right"):
            ax.spines[sp].set_visible(False)
    for ax in axes.flat[len(sweeps) + 1:]:
        ax.axis("off")
    fig.suptitle(f"{title} (band = min..max over {res['config']['seeds']} noise seeds; dashed = {limit:g}; "
                 f"nominal mean {nom:.2f})", fontsize=10, x=0.01, ha="left")
    fig.savefig(path, dpi=140)
    plt.close(fig)


def plot(res):
    plot_metric(res, RESULTS / "model_uncertainty_tracking.png", "cross_track_max_m",
                "max cross-track error [m]", "Waypoint tracking under model error")
    plot_metric(res, RESULTS / "model_uncertainty_tilt.png", "tilt_deg",
                "peak roll/pitch [deg]", "Attitude under model error")


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--seeds", type=int, default=20)
    ap.add_argument("--draws", type=int, default=100)
    ap.add_argument("--workers", type=int, default=2)
    ap.add_argument("--plot-only", action="store_true")
    a = ap.parse_args()
    out_json = RESULTS / "model_uncertainty.json"
    if a.plot_only:
        res = json.loads(out_json.read_text())
    else:
        res = run_study(seeds=a.seeds, draws=a.draws, workers=a.workers)
        out_json.write_text(json.dumps(res, indent=1))
    plot(res)
    print(f"wrote {out_json} and the two figures in {RESULTS}")
