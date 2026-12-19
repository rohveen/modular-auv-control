"""Write the Python simulator's logs that the C++ parity tests replay.

    python tools/make_parity_traces.py OUTPUT_DIR

Writes OUTPUT_DIR/step.csv and OUTPUT_DIR/mission.csv in the shared log format (docs/log_format.md),
using the standard scenarios with their default noise seeds. ctest runs this automatically.
"""
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

from auv.logio import write_log
from auv.scenarios import CURRENT, GUST, run_mission, run_step
from auv.thrusters import ThrusterConfig


def write_allocator_cases(path, n=2000, seed=7):
    """Random force/torque requests at several scales, so the saturating branch is exercised too
    (the standard scenarios never reach the 40 N thruster limit). Row: 6 requested tau, 8 thrusts."""
    rng = np.random.default_rng(seed)
    cfg = ThrusterConfig()
    scale = rng.choice([1.0, 10.0, 60.0, 300.0], size=(n, 1))
    taus = rng.normal(size=(n, 6)) * scale * np.array([1, 1, 1, 0.1, 0.1, 0.1])
    with open(path, "w") as f:
        f.write("# allocator cases: tau_X..tau_N, then u_0..u_7\n")
        for tau in taus:
            row = list(tau) + list(cfg.allocate(tau))
            f.write(",".join(repr(float(v)) for v in row) + "\n")
    return int((np.abs(taus @ cfg.B_pinv.T).max(axis=1) > cfg.max_thrust).sum())

if __name__ == "__main__":
    if len(sys.argv) != 2:
        sys.exit(__doc__)
    out = Path(sys.argv[1])
    out.mkdir(parents=True, exist_ok=True)
    step_log, _ = run_step()
    write_log(out / "step.csv", step_log)
    mission_log, _, _, _ = run_mission(CURRENT, GUST)
    write_log(out / "mission.csv", mission_log)
    saturated = write_allocator_cases(out / "allocator_cases.csv")
    print(f"{saturated} of 2000 allocator cases saturate")
    print(f"wrote {out / 'step.csv'} ({len(step_log['t'])} rows) and {out / 'mission.csv'} ({len(mission_log['t'])} rows)")
