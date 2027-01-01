"""Does feeding forward the Munk moment fix the roll/pitch tilt, and what if the added masses it assumes are wrong?

The nominal 10.8 deg pitch peak is the Munk moment (docs/attitude_study.md). The controller can cancel it with
  roll  v*w*(Za - Ya),   pitch  u*w*(Xa - Za)     (measured body velocities, assumed added masses 5.5, 12.7, 14.57 kg).
Candidates (attitude kp / kd / ki): A default PD 4 / 1.5;  B PD + feedforward;  C PID 4 / 1.5 / ki 6;  D PID + feedforward.
The plant is perturbed; the feedforward always uses the NOMINAL added masses, so a perturbed plant is a model error.

Bar, written before the first run. A feedforward candidate (B or D) passes if, against its own base (B against A, D against C):
  1. nominal: mean over 10 seeds of the peak roll/pitch is at most 5 deg;
  2. added-mass model error: with the plant's heave added mass +30 %, heave -30 %, surge +30 % and surge -30 % (5 seeds each),
     and with all added masses +-30 %, the peak tilt is at most 15 deg and no worse than the base's in the same case;
  3. the other worst cases (centre of buoyancy +-3 cm in x and y, thrust -30 %; 5 seeds): no worse than the base's by more than 1 deg;
  4. Monte Carlo (the same 100 draws as before): not more draws at or above 15 deg than the base, and none fail another criterion
     (cross-track, depth overshoot, depth error, completion);
  5. no regression, nominal: heading overshoot at most 2 points above the base's, mean cross-track RMS at most 0.01 m above it,
     peak thruster command under 40 N, and mean thruster command change per step (mission) at most 1.5 times the base's;
  6. with a thruster dead zone of 0.5 N and of 1.0 N (nominal, 10 seeds): peak tilt at most 15 deg.
Criterion 6 is expected to need the base to be PID (C and D); it is reported for all four.

Round 2 (python experiments/munk_study.py estimated): the same bar, unchanged, with the feedforward fed by the EKF's
water-relative velocity (auv/current_estimator.py, round-2 tuning, frozen before this run) instead of the ground velocity.
Candidates B' and D' are compared with the round-1 A and C (read from results/munk_study.json; same seeds and code).

    python experiments/munk_study.py            # round 1: ground velocity
    python experiments/munk_study.py estimated  # round 2
"""
import json
import sys
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

import numpy as np

import model_uncertainty as mu
from auv.controller import Gains
from auv.current_estimator import RelativeVelocityEstimator
from auv.thrusters import ThrusterConfig
from auv.vehicle import VehicleParams

RESULTS = Path(__file__).resolve().parent.parent / "results"
NOMINAL_ADDED = VehicleParams().added[:3]
CANDIDATES = {
    "A default PD": dict(attitude=(4.0, 1.5), ki=0.0, ff=False),
    "B PD + feedforward": dict(attitude=(4.0, 1.5), ki=0.0, ff=True),
    "C PID 4/1.5 ki 6": dict(attitude=(4.0, 1.5), ki=6.0, ff=False),
    "D PID 4/1.5 ki 6 + feedforward": dict(attitude=(4.0, 1.5), ki=6.0, ff=True),
    "B' PD + feedforward (estimated)": dict(attitude=(4.0, 1.5), ki=0.0, ff=True, est=True),
    "D' PID 4/1.5 ki 6 + feedforward (estimated)": dict(attitude=(4.0, 1.5), ki=6.0, ff=True, est=True),
}
MODEL_ERROR = [{"added_heave": 30}, {"added_heave": -30}, {"added_surge": 30}, {"added_surge": -30},
               {"added_mass": 30}, {"added_mass": -30}]
OTHER_WORST = [{"cb_offset_x": 3}, {"cb_offset_x": -3}, {"cb_offset_y": 3}, {"cb_offset_y": -3}, {"thrust_gain": -30}]
DEAD_ZONES = [0.5, 1.0]


def gains_for(c):
    return Gains(attitude=c["attitude"], attitude_ki=c["ki"], munk_added=NOMINAL_ADDED if c["ff"] else None)


def job(args):
    cname, values, seed, dz = args
    thr = ThrusterConfig(dead_zone=dz) if dz else None
    est = (lambda v: RelativeVelocityEstimator(q_cur_z=0.002)) if CANDIDATES[cname].get("est") else None
    return mu.evaluate(values, seed, gains=gains_for(CANDIDATES[cname]), thrusters=thr, estimator=est)


def mean(runs, k):
    return float(np.mean([r[k] for r in runs]))


def study(names, workers=2, log=print):
    rng = np.random.default_rng(0)
    draws = [mu.draw_mc(rng) for _ in range(100)]
    res = {}
    with ProcessPoolExecutor(max_workers=workers) as ex:
        for cname in names:
            nom = list(ex.map(job, [(cname, {}, s, 0.0) for s in range(10)]))
            cases = {}
            for case in MODEL_ERROR + OTHER_WORST:
                runs = list(ex.map(job, [(cname, case, s, 0.0) for s in range(5)]))
                cases[json.dumps(case)] = {"tilt_deg": mean(runs, "tilt_deg"), "tilt_max_deg": max(r["tilt_deg"] for r in runs),
                                           "cross_track_max_m": mean(runs, "cross_track_max_m")}
            dz = {}
            for d in DEAD_ZONES:
                runs = list(ex.map(job, [(cname, {}, s, d) for s in range(10)]))
                dz[f"{d:g}"] = {"tilt_max_deg": max(r["tilt_deg"] for r in runs)}
            mc = list(ex.map(job, [(cname, d, i, 0.0) for i, d in enumerate(draws)], chunksize=4))
            other = sum(1 for r in mc if (not r["completed"]) or r["cross_track_max_m"] >= 1.0 or
                        r["depth_overshoot_pct"] >= 10.0 or r["depth_sse_m"] >= 0.05)
            res[cname] = {
                "nominal": {k: mean(nom, k) for k in ("tilt_deg", "cross_track_rmse_m", "heading_overshoot_pct",
                                                      "peak_thruster_N", "mean_du")},
                "cases": cases, "dead_zone": dz,
                "mc": {"n_tilt_over_15": int(sum(r["tilt_deg"] >= 15.0 for r in mc)), "tilt_max": float(max(r["tilt_deg"] for r in mc)),
                       "tilt_mean": mean(mc, "tilt_deg"), "n_other_fail": int(other)},
            }
            log(f"{cname}: done")
    if "A default PD" not in res:  # round 2 compares with the stored round-1 results
        res.update({k: v for k, v in json.loads((RESULTS / "munk_study.json").read_text()).items()
                    if k in ("A default PD", "C PID 4/1.5 ki 6")})
    pairs = (("B PD + feedforward", "A default PD"), ("D PID 4/1.5 ki 6 + feedforward", "C PID 4/1.5 ki 6"),
             ("B' PD + feedforward (estimated)", "A default PD"), ("D' PID 4/1.5 ki 6 + feedforward (estimated)", "C PID 4/1.5 ki 6"))
    for ff, base in pairs:
        if ff not in res:
            continue
        r, b = res[ff], res[base]
        crit = {
            "1 nominal tilt <= 5": r["nominal"]["tilt_deg"] <= 5.0,
            "2 model error": all(r["cases"][json.dumps(c)]["tilt_deg"] <= 15.0 and
                                 r["cases"][json.dumps(c)]["tilt_deg"] <= b["cases"][json.dumps(c)]["tilt_deg"] for c in MODEL_ERROR),
            "3 other worst cases": all(r["cases"][json.dumps(c)]["tilt_deg"] <= b["cases"][json.dumps(c)]["tilt_deg"] + 1.0 for c in OTHER_WORST),
            "4 Monte Carlo": r["mc"]["n_tilt_over_15"] <= b["mc"]["n_tilt_over_15"] and r["mc"]["n_other_fail"] == 0,
            "5 no regression": (r["nominal"]["heading_overshoot_pct"] <= b["nominal"]["heading_overshoot_pct"] + 2.0 and
                                r["nominal"]["cross_track_rmse_m"] <= b["nominal"]["cross_track_rmse_m"] + 0.01 and
                                r["nominal"]["peak_thruster_N"] < 40.0 and r["nominal"]["mean_du"] <= 1.5 * b["nominal"]["mean_du"]),
            "6 dead zone 0.5 and 1.0 <= 15": all(r["dead_zone"][f"{d:g}"]["tilt_max_deg"] <= 15.0 for d in DEAD_ZONES),
        }
        r["criteria"] = crit
        r["passes"] = bool(all(crit.values()))
    return res


if __name__ == "__main__":
    est = len(sys.argv) > 1 and sys.argv[1] == "estimated"
    names = [n for n in CANDIDATES if ("est" in CANDIDATES[n]) == est]
    res = study(names)
    (RESULTS / ("munk_study_estimated.json" if est else "munk_study.json")).write_text(json.dumps(res, indent=1))
    for cname, r in res.items():
        n = r["nominal"]
        print(f"\n{cname}: nominal tilt {n['tilt_deg']:.1f} deg, cte rms {n['cross_track_rmse_m']:.3f}, hdg ovs {n['heading_overshoot_pct']:.2f}, "
              f"peak {n['peak_thruster_N']:.1f} N, mean du {n['mean_du']:.4f}; MC >=15: {r['mc']['n_tilt_over_15']} (max {r['mc']['tilt_max']:.1f}, "
              f"other fails {r['mc']['n_other_fail']}); dead zone tilt " + ", ".join(f"{k} N: {v['tilt_max_deg']:.1f}" for k, v in r["dead_zone"].items()))
        print("   cases: " + "; ".join(f"{k} {v['tilt_deg']:.1f}" for k, v in r["cases"].items()))
        if "criteria" in r:
            print("   criteria:", r["criteria"], "-> PASSES" if r["passes"] else "-> does not pass")
