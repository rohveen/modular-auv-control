"""Does a depth filter earn its place? Compares raw depth, a scalar Kalman filter and the repo's
2-state (depth + rate) filter on the depth/heading step scenario, over many noise seeds.

    python experiments/depth_filter_comparison.py                 # at the simulator's real noise (0.01 m)
    python experiments/depth_filter_comparison.py --noise-sweep   # raw vs 2-state filter at 0.01, 0.05, 0.15 m

Every variant sees the same seeds, so differences are paired. The filter's measurement noise r
is always the sensor variance actually used, except for the "old demo setting" row, which keeps
the r = 0.05 that run_demo.py used before it was found to be 500x too large.
"""
import argparse
import sys
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

import numpy as np

from auv.estimator import DepthKalmanFilter
from auv.scenarios import DEPTH_FILTER_Q, run_step


class ScalarDepthFilter:
    """Baseline: scalar Kalman filter with a 'depth does not change on its own' model."""

    def __init__(self, q, r):
        self.q, self.r, self.x, self.p = q, r, None, 1.0

    def update(self, z, dt):
        if self.x is None:
            self.x = z
            return z
        p_pred = self.p + self.q
        k = p_pred / (p_pred + self.r)
        self.x += k * (z - self.x)
        self.p = (1.0 - k) * p_pred
        return self.x


VARIANTS = {
    "raw (no filter)": lambda sigma: None,
    "scalar, r=0.05 (old demo setting)": lambda sigma: ScalarDepthFilter(1e-3, 0.05),
    "scalar, r matched to sensor": lambda sigma: ScalarDepthFilter(1e-4, sigma ** 2),
    "2-state (auv.estimator)": lambda sigma: DepthKalmanFilter(DEPTH_FILTER_Q, sigma ** 2),
}
COLS = [("est_err", "depth est. error [m]"), ("est_err_move", "... while moving [m]"),
        ("settle", "settling [s]"), ("over", "overshoot [%]"), ("jitter", "vertical thrust jitter [N/step]")]


def job(args):
    name, seed, sigma = args
    log, m = run_step(seed=seed, depth_sigma=sigma,
                      depth_filter=lambda veh: VARIANTS[name](veh.sigma[2]))
    t, z = log["t"], log["eta"][:, 2]
    err = log["depth_est"] - z
    d = m["depth_step_0.5m_to_2.5m"]
    steady = t > 10.0
    return {"est_err": np.sqrt(np.mean(err ** 2)),
            "est_err_move": np.sqrt(np.mean(err[(t > 1.0) & (t < 7.0)] ** 2)),
            "settle": d["settling_time_s"], "over": d["overshoot_pct"],
            "jitter": np.mean(np.abs(np.diff(log["u_cmd"][steady][:, 4:], axis=0)))}


def evaluate(names, seeds, sigma, workers):
    jobs = [(n, s, sigma) for n in names for s in seeds]
    with ProcessPoolExecutor(workers) as ex:
        out = list(ex.map(job, jobs))
    res = {}
    for i, n in enumerate(names):
        rows = out[i * len(seeds):(i + 1) * len(seeds)]
        res[n] = {c: np.array([r[c] for r in rows]) for c, _ in COLS}
    return res


def print_tables(res, raw="raw (no filter)"):
    print(f"| variant | " + " | ".join(label for _, label in COLS) + " |")
    print("|---|" + "---|" * len(COLS))
    for n, r in res.items():
        print(f"| {n} | " + " | ".join(f"{r[c].mean():.4f} ± {r[c].std(ddof=1):.4f}" for c, _ in COLS) + " |")
    print("\nPaired difference from raw (mean ± standard error):\n")
    print(f"| variant | " + " | ".join(label for _, label in COLS) + " |")
    print("|---|" + "---|" * len(COLS))
    for n, r in res.items():
        if n == raw:
            continue
        cells = []
        for c, _ in COLS:
            d = r[c] - res[raw][c]
            cells.append(f"{d.mean():+.4f} ± {d.std(ddof=1) / np.sqrt(len(d)):.4f}")
        print(f"| {n} | " + " | ".join(cells) + " |")


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--seeds", type=int, default=20)
    ap.add_argument("--noise-sweep", action="store_true")
    ap.add_argument("--workers", type=int, default=2)
    a = ap.parse_args()
    seeds = range(a.seeds)
    if a.noise_sweep:
        for sigma in (0.01, 0.05, 0.15):
            print(f"\n### depth sensor noise sigma = {sigma} m ({a.seeds} seeds, same seeds for both rows)\n")
            res = evaluate(["raw (no filter)", "2-state (auv.estimator)"], seeds, sigma, a.workers)
            print_tables(res)
    else:
        print(f"### depth sensor noise sigma = 0.01 m, the simulator's default ({a.seeds} seeds)\n")
        print_tables(evaluate(list(VARIANTS), seeds, None, a.workers))
