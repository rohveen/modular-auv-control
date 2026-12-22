"""Do the Python and the C++ control core behave the same in closed loop?

    python experiments/backend_comparison.py            # 20 seeds, both scenarios
    python experiments/backend_comparison.py --seeds 5

For each seed the same scenario (same simulator noise) is run once with backend="python" and once
with backend="cpp". The controller sees different last digits only if the two implementations round
differently, so the differences reported here are the whole story of "are they the same program?".
Reported: the largest difference over seeds in every scenario metric and in the logged trajectory,
and the spread of the metric across seeds for scale. Exit status 1 if any metric differs by more
than --tol (default 1e-6, relative to the larger of the two values or 1).
"""
import argparse
import sys
import time
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

from auv.backends import cpp_available
from auv.scenarios import CURRENT, GUST, run_mission, run_step


def flatten(d, prefix=""):
    out = {}
    for k, v in d.items():
        if isinstance(v, dict):
            out.update(flatten(v, f"{prefix}{k}."))
        else:
            out[f"{prefix}{k}"] = float(v)
    return out


def run_both(scenario, seed):
    results = {}
    for backend in ("python", "cpp"):
        t0 = time.perf_counter()
        if scenario == "step":
            log, metrics = run_step(seed=seed, backend=backend)
        else:
            current, gust = (CURRENT, GUST) if scenario == "mission (current)" else ((0.0, 0.0, 0.0), 0.0)
            log, _, _, metrics = run_mission(current, gust, seed=seed, backend=backend)
        results[backend] = (log, flatten(metrics), time.perf_counter() - t0)
    return results


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--seeds", type=int, default=20)
    ap.add_argument("--tol", type=float, default=1e-6)
    args = ap.parse_args()
    if not cpp_available():
        sys.exit("The C++ module is not built; see docs/cpp_build.md ('Building the Python module').")

    ok = True
    for scenario in ("step", "mission (current)", "mission (still water)"):
        metric_diff, spread, traj = {}, {}, {"eta": 0.0, "tau": 0.0, "u_cmd": 0.0}
        values, time_py, time_cpp, length_ok = {}, 0.0, 0.0, True
        for seed in range(args.seeds):
            r = run_both(scenario, seed)
            (lp, mp, tp), (lc, mc, tc) = r["python"], r["cpp"]
            time_py, time_cpp = time_py + tp, time_cpp + tc
            if len(lp["t"]) != len(lc["t"]):
                length_ok = False
                continue
            for k in traj:
                traj[k] = max(traj[k], float(np.abs(lp[k] - lc[k]).max()))
            for k in mp:
                metric_diff[k] = max(metric_diff.get(k, 0.0), abs(mp[k] - mc[k]) / max(1.0, abs(mp[k]), abs(mc[k])))
                values.setdefault(k, []).append(mp[k])
        for k, v in values.items():
            spread[k] = float(np.std(v))
        print(f"\n{scenario}: {args.seeds} seeds, run time python {time_py:.1f}s, cpp {time_cpp:.1f}s")
        if not length_ok:
            print("  FAIL: the two backends produced logs of different length for some seed")
            ok = False
        print("  largest difference in the logged trajectory:",
              ", ".join(f"{k} {v:.1e}" for k, v in traj.items()))
        print(f"  {'metric':44s} {'largest difference':>20s} {'std over seeds':>16s}")
        for k in metric_diff:
            flag = "" if metric_diff[k] <= args.tol else "   <-- exceeds tolerance"
            ok = ok and metric_diff[k] <= args.tol
            print(f"  {k:44s} {metric_diff[k]:20.2e} {spread[k]:16.3e}{flag}")
    print("\nRESULT:", "the backends agree within tolerance" if ok else "the backends DIFFER")
    sys.exit(0 if ok else 1)


if __name__ == "__main__":
    main()
