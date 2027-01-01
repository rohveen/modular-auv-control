"""How well does the model-based EKF (auv/current_estimator.py) recover the water-relative velocity and the current?

Compared with the only alternative the controller has today: using the ground velocity as if it were relative to the water.
Error = RMS of |estimated - true| over the run after a start-up period (mission: t > 20 s, step: t > 5 s); true values come from
the simulator's current. The filter always uses the NOMINAL vehicle model; the plant is perturbed (model error).
Tuning (q_acc = q_cur = 0.05) was chosen on development seeds 100-101, which this study does not use.

Bar, written before the first run (seeds 0-9 nominal, 5 seeds per case):
  E1 nominal mission: water-relative velocity error RMS at most 0.03 m/s (ground-velocity baseline about 0.185);
  E2 nominal mission: horizontal current error RMS at most 0.03 m/s;
  E3 nominal step run: water-relative velocity error RMS at most 0.05 m/s (the step has fast transients);
  E4 Monte Carlo (the same 100 draws as docs/model_uncertainty.md, mission): estimator error below the ground-velocity baseline
     in at least 95 draws, and at most 0.08 m/s in at least 90 draws;
  E5 each one-factor case at its largest level (7 factors, both signs): estimator error not above the ground baseline in any of them.
Expected from the development runs, not part of the bar: thrust-gain and drag errors cannot be told apart from a current by a
filter that only sees ground velocity, so E4 and E5 may fail at the 0.08 m/s level for those.

    python experiments/estimator_study.py
"""
import json
import sys
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

import numpy as np

import model_uncertainty as mu
from auv.current_estimator import RelativeVelocityEstimator
from auv.frames import rot_zyx
from auv.scenarios import CURRENT, GUST, run_mission, run_step
from auv.vehicle import SimulatedVehicle

RESULTS = Path(__file__).resolve().parent.parent / "results"
# Round 1 used the same random-walk noise for all three current components; round 2 (added after round 1 failed, bar unchanged)
# uses a small vertical one: python experiments/estimator_study.py 1 (or 2, the default)
LARGEST = {f: (levels[0], levels[-1]) for f, (_, _, levels) in mu.FACTORS.items()}


def errors(log, tmin):
    veh = SimulatedVehicle(current=CURRENT, gust_amp=GUST)
    t = log["t"]
    idx = np.where(t > tmin)[0]
    vr = np.array([log["nu"][k][:3] - rot_zyx(*log["eta"][k][3:]).T @ veh.current(t[k])[0] for k in idx])
    vc = np.array([veh.current(t[k])[0] for k in idx])
    est = np.sqrt(np.mean(np.sum((log["v_rel_est"][idx] - vr) ** 2, axis=1)))
    cur = np.sqrt(np.mean(np.sum((log["vc_est"][idx][:, :2] - vc[:, :2]) ** 2, axis=1)))
    base = np.sqrt(np.mean(np.sum((log["meas_nu"][idx][:, :3] - vr) ** 2, axis=1)))
    return float(est), float(cur), float(base)


def job(args):
    values, seed, kind, q_cur_z = args
    params, gain = mu.make_vehicle(values)
    est = lambda v: RelativeVelocityEstimator(q_cur_z=q_cur_z)
    if kind == "step":
        log, _ = run_step(seed=seed, params=params, thrust_gain=gain, estimator=est)
        return errors(log, 5.0)
    log, _, _, _ = run_mission(CURRENT, GUST, seed=seed, params=params, thrust_gain=gain, estimator=est)
    return errors(log, 20.0)


def study(q_cur_z, workers=2):
    rng = np.random.default_rng(0)
    draws = [mu.draw_mc(rng) for _ in range(100)]
    with ProcessPoolExecutor(max_workers=workers) as ex:
        nom_m = np.array(list(ex.map(job, [({}, s, "mission", q_cur_z) for s in range(10)])))
        nom_s = np.array(list(ex.map(job, [({}, s, "step", q_cur_z) for s in range(10)])))
        cases, jobs = [], []
        for f, (lo, hi) in LARGEST.items():
            for lv in (lo, hi):
                cases.append((f, lv))
                jobs += [({f: lv}, s, "mission", q_cur_z) for s in range(5)]
        case_res = np.array(list(ex.map(job, jobs))).reshape(len(cases), 5, 3).mean(axis=1)
        mc = np.array(list(ex.map(job, [(d, i, "mission", q_cur_z) for i, d in enumerate(draws)], chunksize=4)))
    res = {
        "nominal_mission": {"v_rel_rms": float(nom_m[:, 0].mean()), "v_rel_rms_max": float(nom_m[:, 0].max()),
                            "current_rms": float(nom_m[:, 1].mean()), "ground_baseline": float(nom_m[:, 2].mean())},
        "nominal_step": {"v_rel_rms": float(nom_s[:, 0].mean()), "v_rel_rms_max": float(nom_s[:, 0].max()),
                         "ground_baseline": float(nom_s[:, 2].mean())},
        "cases": {f"{f} {lv:+g}": {"v_rel_rms": float(r[0]), "ground_baseline": float(r[2])} for (f, lv), r in zip(cases, case_res)},
        "monte_carlo": {"better_than_ground": int(np.sum(mc[:, 0] < mc[:, 2])), "at_most_0.08": int(np.sum(mc[:, 0] <= 0.08)),
                        "median": float(np.median(mc[:, 0])), "worst": float(mc[:, 0].max()),
                        "ground_median": float(np.median(mc[:, 2]))},
    }
    res["criteria"] = {
        "E1": res["nominal_mission"]["v_rel_rms"] <= 0.03, "E2": res["nominal_mission"]["current_rms"] <= 0.03,
        "E3": res["nominal_step"]["v_rel_rms"] <= 0.05,
        "E4": res["monte_carlo"]["better_than_ground"] >= 95 and res["monte_carlo"]["at_most_0.08"] >= 90,
        "E5": all(c["v_rel_rms"] <= c["ground_baseline"] for c in res["cases"].values()),
    }
    res["passes"] = bool(all(res["criteria"].values()))
    return res


if __name__ == "__main__":
    round_ = sys.argv[1] if len(sys.argv) > 1 else "2"
    res = study(None if round_ == "1" else 0.002)
    (RESULTS / ("estimator_study_round1.json" if round_ == "1" else "estimator_study.json")).write_text(json.dumps(res, indent=1))
    n, s, m = res["nominal_mission"], res["nominal_step"], res["monte_carlo"]
    print(f"nominal mission: v_rel {n['v_rel_rms']:.3f} (worst seed {n['v_rel_rms_max']:.3f}), current {n['current_rms']:.3f}, ground baseline {n['ground_baseline']:.3f}")
    print(f"nominal step:    v_rel {s['v_rel_rms']:.3f} (worst seed {s['v_rel_rms_max']:.3f}), ground baseline {s['ground_baseline']:.3f}")
    print(f"Monte Carlo: better than ground in {m['better_than_ground']}/100, <= 0.08 in {m['at_most_0.08']}/100, median {m['median']:.3f} (ground {m['ground_median']:.3f}), worst {m['worst']:.3f}")
    for k, c in res["cases"].items():
        print(f"  {k:20s} estimator {c['v_rel_rms']:.3f}  ground {c['ground_baseline']:.3f}")
    print(res["criteria"], "-> PASSES" if res["passes"] else "-> does not pass")
