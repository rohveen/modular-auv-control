"""One-gain sweep: step response plus both waypoint missions, over many noise seeds.

    python experiments/gain_sweep.py heading_kp 4 6 8
    python experiments/gain_sweep.py depth_kp 60 75 90 120
    python experiments/gain_sweep.py depth_kp 60 75 90 --no-filter     # raw depth, no Kalman filter
    python experiments/gain_sweep.py heading_rate 0 30 50 80           # heading reference rate limit [deg/s]; 0 = off

Everything else stays at the defaults in auv/controller.py and auv/scenarios.py.
"""
import argparse
import sys
from concurrent.futures import ProcessPoolExecutor
from dataclasses import replace
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

import numpy as np

from auv.controller import Gains
from auv.scenarios import CURRENT, GUST, no_depth_filter, run_mission, run_step

LOOP = {"heading_kp": ("heading", "heading_step_0_to_60deg"), "depth_kp": ("depth", "depth_step_0.5m_to_2.5m"),
        "heading_rate": ("heading_rate", "heading_step_0_to_60deg")}


def make_gains(gain, value):
    field, _ = LOOP[gain]
    g = Gains()
    if gain == "heading_rate":   # value in deg/s, 0 switches the reference filter off
        return replace(g, heading_rate=None if value == 0 else np.radians(value))
    return replace(g, **{field: (value, *getattr(g, field)[1:])})


def job(args):
    gain, value, seed, raw = args
    g = make_gains(gain, value)
    kw = {"depth_filter": no_depth_filter} if raw else {}
    log, m = run_step(seed=seed, gains=g, **kw)
    s = m[LOOP[gain][1]]
    _, _, _, mc = run_mission(CURRENT, GUST, seed=seed, gains=g, **kw)
    _, _, _, mn = run_mission((0, 0, 0), 0.0, seed=seed, gains=g, **kw)
    return {"rise": s["rise_time_s"], "over": s["overshoot_pct"], "settle": s["settling_time_s"],
            "sse": s["steady_state_error"], "yaw": float(np.max(np.abs(log["tau"][:, 5]))), "tilt": m["peak_roll_pitch_deg"], "peak": m["peak_thruster_cmd_N"],
            "rms_c": mc["cross_track_rmse_m"], "max_c": mc["cross_track_max_m"], "rms_n": mn["cross_track_rmse_m"]}


COLS = [("rise", "rise [s]"), ("over", "overshoot [%]"), ("settle", "settling [s]"), ("sse", "steady-state error"), ("yaw", "peak yaw torque [N m]"),
        ("tilt", "peak roll/pitch [deg]"), ("peak", "peak thruster [N]"),
        ("rms_c", "mission RMS, current [m]"), ("max_c", "mission max, current [m]"), ("rms_n", "mission RMS, no current [m]")]

if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("gain", choices=list(LOOP))
    ap.add_argument("values", type=float, nargs="+")
    ap.add_argument("--seeds", type=int, default=20)
    ap.add_argument("--workers", type=int, default=2)
    ap.add_argument("--no-filter", action="store_true", help="feed raw depth to the controller")
    a = ap.parse_args()
    jobs = [(a.gain, v, s, a.no_filter) for v in a.values for s in range(a.seeds)]
    with ProcessPoolExecutor(a.workers) as ex:
        out = list(ex.map(job, jobs))
    print(f"### {a.gain} sweep, {a.seeds} seeds, mean ± std over seeds"
          + (", raw depth (no filter)" if a.no_filter else ", 2-state depth filter") + "\n")
    print(f"| {a.gain} | " + " | ".join(label for _, label in COLS) + " |")
    print("|---|" + "---|" * len(COLS))
    for i, v in enumerate(a.values):
        rows = out[i * a.seeds:(i + 1) * a.seeds]
        cells = [f"{np.mean([r[c] for r in rows]):.3f} ± {np.std([r[c] for r in rows], ddof=1):.3f}" for c, _ in COLS]
        print(f"| {v:g} | " + " | ".join(cells) + " |")
