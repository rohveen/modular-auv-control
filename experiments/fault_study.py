"""Thruster failures: how much does the allocator need to know, and what can it save?

The vehicle has 8 thrusters (4 horizontal, 4 vertical). Losing any ONE keeps full 6-DOF authority (the reduced allocation matrix
still has rank 6); losing two of the same group loses a degree of freedom. Here each fault is injected into the simulated vehicle
only (auv.vehicle faults) and the allocator is either not told ("none": the original behaviour, a failed thruster's share is
simply lost) or told exactly, from the moment it happens ("oracle": the best any detector could do; detection is a separate step).
Faults: the step run has the fault from t = 0 (so the step response happens with it); the mission has it from t = 10 s (mid first leg).
Default gains (PD attitude loop, no feedforward). The controller and guidance are unchanged.

Per run the five criteria of the model-uncertainty study: mission completed, cross-track maximum under 1 m, peak roll/pitch under
15 deg (whole run, including the 10.8 deg the nominal run already has), depth step overshoot under 10 %, depth error under 5 cm.

Bar, written before the first run (10 seeds per case):
  G1  oracle knowledge passes all five criteria on every seed for every single dead thruster (8 cases) and every single
      thruster at 50 % (8 cases);
  G2  oracle knowledge passes all five criteria on every seed for every pair of failed thrusters from DIFFERENT groups (16 pairs,
      5 seeds);
  G3  with no fault, telling the allocator "all healthy" changes nothing (tested separately, tests/test_faults.py).
Reported, not part of the bar: the same cases with "none" (what an unaware vehicle does), and the 12 same-group pairs, which lose
a degree of freedom, with "oracle" (5 seeds).

    python experiments/fault_study.py
"""
import itertools
import json
import sys
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

import numpy as np

import model_uncertainty as mu
from auv.thrusters import NAMES

RESULTS = Path(__file__).resolve().parent.parent / "results"
MISSION_FAULT_T = 10.0
GROUP = [0, 0, 0, 0, 1, 1, 1, 1]  # horizontal, vertical


def faults_for(idx, gain):
    step = [(0.0, i, gain) for i in idx]
    mission = [(MISSION_FAULT_T, i, gain) for i in idx]
    return step, mission


def job(args):
    idx, gain, knowledge, seed = args
    step, mission = faults_for(idx, gain)
    r = mu.evaluate({}, seed, faults=mission, step_faults=step, fault_knowledge=knowledge)
    return {k: r[k] for k in ("pass", "completed", "cross_track_max_m", "tilt_deg", "depth_overshoot_pct", "depth_sse_m",
                              "heading_overshoot_pct", "peak_thruster_N")}


def summarise(runs):
    return {"pass_all_seeds": bool(all(r["pass"] for r in runs)), "n_pass": int(sum(r["pass"] for r in runs)), "n": len(runs),
            "completed": int(sum(r["completed"] for r in runs)),
            "cross_track_max_m": float(max(r["cross_track_max_m"] for r in runs)),
            "tilt_deg": float(max(r["tilt_deg"] for r in runs)),
            "depth_overshoot_pct": float(max(r["depth_overshoot_pct"] for r in runs)),
            "depth_sse_m": float(max(r["depth_sse_m"] for r in runs)),
            "peak_thruster_N": float(max(r["peak_thruster_N"] for r in runs))}


def study(workers=2):
    cases = []  # (label, indices, gain, knowledge, seeds)
    for gain in (0.0, 0.5):
        for i in range(8):
            for k in ("none", "oracle"):
                cases.append((f"{NAMES[i]} {'dead' if gain == 0 else '50 %'}", (i,), gain, k, 10))
    pairs = list(itertools.combinations(range(8), 2))
    for i, j in pairs:
        kind = "same group" if GROUP[i] == GROUP[j] else "different groups"
        cases.append((f"{NAMES[i]} + {NAMES[j]} dead ({kind})", (i, j), 0.0, "oracle", 5))
    jobs = [(idx, gain, k, s) for _, idx, gain, k, n in cases for s in range(n)]
    with ProcessPoolExecutor(max_workers=workers) as ex:
        runs = list(ex.map(job, jobs, chunksize=5))
    res, pos = {}, 0
    for label, idx, gain, k, n in cases:
        res[f"{label} | {k}"] = summarise(runs[pos:pos + n])
        res[f"{label} | {k}"]["group"] = "pair-same" if len(idx) == 2 and GROUP[idx[0]] == GROUP[idx[1]] else \
            ("pair-diff" if len(idx) == 2 else "single")
        pos += n
    sel = lambda pred: [v for k, v in res.items() if pred(k, v)]
    res["criteria"] = {
        "G1 single dead, oracle": all(v["pass_all_seeds"] for v in sel(lambda k, v: v["group"] == "single" and " dead " in k and k.endswith("oracle"))),
        "G1 single 50 %, oracle": all(v["pass_all_seeds"] for v in sel(lambda k, v: v["group"] == "single" and "50 %" in k and k.endswith("oracle"))),
        "G2 different-group pairs, oracle": all(v["pass_all_seeds"] for v in sel(lambda k, v: v["group"] == "pair-diff")),
    }
    res["passes"] = bool(all(res["criteria"].values()))
    return res


if __name__ == "__main__":
    res = study()
    (RESULTS / "fault_study.json").write_text(json.dumps(res, indent=1))
    print(f"{'case':58s} {'pass':>5s} {'cte max':>8s} {'tilt':>6s} {'z ovs':>6s} {'z err':>6s} {'peak N':>7s}")
    for k, v in res.items():
        if k in ("criteria", "passes"):
            continue
        print(f"{k:58s} {v['n_pass']:2d}/{v['n']:<2d} {v['cross_track_max_m']:8.2f} {v['tilt_deg']:6.1f} {v['depth_overshoot_pct']:6.1f} "
              f"{v['depth_sse_m']:6.3f} {v['peak_thruster_N']:7.1f}")
    print(res["criteria"], "-> PASSES" if res["passes"] else "-> does not pass")
