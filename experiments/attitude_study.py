"""Is a stiffer PD attitude loop enough? Candidates are judged by a bar fixed before the run.

Roll/pitch inertia including added mass is 0.16 + 0.12 = 0.28 kg m^2, so each candidate keeps a damping
ratio of about 0.7: kd = 1.4 * sqrt(kp * 0.28). Each candidate is run on the nominal vehicle, on the worst
one-at-a-time cases from the model-uncertainty study, and on the same 100 Monte Carlo draws.

The bar (written before running): a candidate clears it cleanly if
  1. all Monte Carlo draws keep peak roll/pitch under 15 deg;
  2. every worst case (centre of buoyancy +-3 cm in x and in y, added mass +30 %, thrust -30 %) has mean peak tilt under 15 deg;
  3. nothing regresses: every Monte Carlo draw still meets the other four criteria, the nominal heading overshoot is no more
     than 2 points above the default loop's, the nominal mean cross-track RMS is no more than 0.01 m above it, and the nominal
     peak thruster command stays under 40 N.
If no PD candidate clears it, the answer is integral action.

The first run of this study showed that bar was incomplete: a stiff PD loop passes it while ringing, because the thrusters
lag by 0.15 s (see below). The second bar adds a ringing check, applied to every candidate and written before the PID candidates were run:
  4. release from 10 deg of pitch with no sensor noise: the pitch amplitude over the last 3 s of 12 s is at most 0.2 deg with the
     normal thruster lag and at most 0.5 deg with the lag doubled, and the thrusters' mean command change per step with noise on is
     at most 1.5 times the default loop's.

    python experiments/attitude_study.py
"""
import json
import os
import sys
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

import numpy as np

import model_uncertainty as mu

RESULTS = Path(__file__).resolve().parent.parent / "results"
INERTIA = 0.28
KPS = [12.0, 16.0, 24.0]
KIS = [1.0, 2.0, 4.0, 6.0]
WORST = [{"cb_offset_x": 3}, {"cb_offset_x": -3}, {"cb_offset_y": 3}, {"cb_offset_y": -3},
         {"added_mass": 30}, {"thrust_gain": -30}]


def candidates():
    out = [("default (4, 1.5)", None)]
    if os.environ.get("ATT_ROUND") == "3":  # round 3: stiffer kp with integral (bars unchanged)
        for kp, ki in ((8, 6), (12, 4), (12, 8)):
            out.append((f"PID kp {kp} ki {ki}", (float(kp), round(1.4 * np.sqrt(kp * INERTIA), 3), float(ki))))
        return out
    for kp in KPS:
        out.append((f"kp {kp:g}", (kp, round(1.4 * np.sqrt(kp * INERTIA), 3))))
    for ki in KIS:
        out.append((f"PID kp 4 kd 1.5 ki {ki:g}", (4.0, 1.5, ki)))
    return out


def release(att, tau, noise, T=12.0):
    """Pitch released from 10 deg, vehicle otherwise at rest: late amplitude [deg] and thruster activity."""
    from dataclasses import replace
    from auv.controller import Gains, VehicleController
    from auv.interfaces import Reference
    from auv.sim import run
    from auv.thrusters import ThrusterConfig
    from auv.vehicle import SimulatedVehicle
    cfg = replace(ThrusterConfig(), time_constant=tau)
    veh = SimulatedVehicle(noise=noise, seed=3, eta0=[0, 0, 1.0, 0, np.radians(10), 0], thrusters=cfg)
    g = Gains() if att is None else Gains(attitude=tuple(att[:2]), attitude_ki=att[2] if len(att) > 2 else 0.0)
    log = run(veh, VehicleController(g), cfg, lambda m: (Reference(depth=1.0, heading=0.0), False), T)
    pitch = np.degrees(log["eta"][:, 4])
    return float(np.abs(pitch[log["t"] > T - 3.0]).max()), float(np.mean(np.abs(np.diff(log["u_cmd"], axis=0))))


def mean(runs, k):
    return float(np.mean([r[k] for r in runs]))


def study(nominal_seeds=10, case_seeds=5, draws=100, workers=2, log=print):
    rng = np.random.default_rng(0)
    mc_draws = [mu.draw_mc(rng) for _ in range(draws)]
    results = {}
    with ProcessPoolExecutor(max_workers=workers) as ex:
        for name, att in candidates():
            nom = list(ex.map(mu.job, [({}, s, att) for s in range(nominal_seeds)]))
            worst = {}
            for case in WORST:
                runs = list(ex.map(mu.job, [(case, s, att) for s in range(case_seeds)]))
                worst[json.dumps(case)] = {"tilt_deg": mean(runs, "tilt_deg"), "cross_track_max_m": mean(runs, "cross_track_max_m")}
            mc = list(ex.map(mu.job, [(d, i, att) for i, d in enumerate(mc_draws)], chunksize=4))
            other_fail = sum(1 for r in mc if (not r["completed"]) or r["cross_track_max_m"] >= 1.0 or
                             r["depth_overshoot_pct"] >= 10.0 or r["depth_sse_m"] >= 0.05)
            results[name] = {
                "attitude": att,
                "nominal": {k: mean(nom, k) for k in ("cross_track_rmse_m", "tilt_deg", "heading_overshoot_pct",
                                                      "heading_settling_s", "peak_thruster_N", "depth_overshoot_pct")},
                "worst_cases": worst,
                "mc": {"tilt_max": float(max(r["tilt_deg"] for r in mc)), "tilt_mean": mean(mc, "tilt_deg"),
                       "n_tilt_over_15": int(sum(r["tilt_deg"] >= 15.0 for r in mc)), "n_other_fail": int(other_fail),
                       "cross_track_max_worst": float(max(r["cross_track_max_m"] for r in mc))},
            }
            rel = {"late_amp_deg": release(att, 0.15, False)[0], "late_amp_double_lag_deg": release(att, 0.30, False)[0],
                   "mean_du_noisy": release(att, 0.15, True)[1]}
            results[name]["ringing"] = rel
            log(f"{name}: done")
    base = results["default (4, 1.5)"]["nominal"]
    base_du = results["default (4, 1.5)"]["ringing"]["mean_du_noisy"]
    for name, r in results.items():
        n = r["nominal"]
        r["clears_bar"] = bool(
            r["mc"]["n_tilt_over_15"] == 0 and all(w["tilt_deg"] < 15.0 for w in r["worst_cases"].values()) and
            r["mc"]["n_other_fail"] == 0 and n["heading_overshoot_pct"] <= base["heading_overshoot_pct"] + 2.0 and
            n["cross_track_rmse_m"] <= base["cross_track_rmse_m"] + 0.01 and n["peak_thruster_N"] < 40.0)
        rg = r["ringing"]
        r["clears_bar_with_ringing"] = bool(r["clears_bar"] and rg["late_amp_deg"] <= 0.2 and
                                            rg["late_amp_double_lag_deg"] <= 0.5 and rg["mean_du_noisy"] <= 1.5 * base_du)
    return results


if __name__ == "__main__":
    res = study()
    (RESULTS / ("attitude_study_round3.json" if os.environ.get("ATT_ROUND") == "3" else "attitude_study.json")).write_text(json.dumps(res, indent=1))
    print(f"{'candidate':18s} {'nom tilt':>8s} {'worst case tilt':>16s} {'MC >15':>7s} {'MC max':>7s} {'hdg ovs':>8s} {'hdg settle':>10s} {'cte rms':>8s} {'peak N':>7s} bar1 bar2 {'ring':>6s} {'ring2x':>6s} {'du x':>5s}")
    for name, r in res.items():
        n = r["nominal"]
        print(f"{name:18s} {n['tilt_deg']:8.1f} {max(w['tilt_deg'] for w in r['worst_cases'].values()):16.1f} "
              f"{r['mc']['n_tilt_over_15']:7d} {r['mc']['tilt_max']:7.1f} {n['heading_overshoot_pct']:8.2f} "
              f"{n['heading_settling_s']:10.2f} {n['cross_track_rmse_m']:8.3f} {n['peak_thruster_N']:7.1f} {str(r['clears_bar']):5s} {str(r['clears_bar_with_ringing']):5s} {r['ringing']['late_amp_deg']:6.2f} {r['ringing']['late_amp_double_lag_deg']:6.2f} {r['ringing']['mean_du_noisy'] / res['default (4, 1.5)']['ringing']['mean_du_noisy']:5.2f}")
