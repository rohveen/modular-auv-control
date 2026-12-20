"""Write the Python simulator's logs that the C++ parity tests replay.

    python tools/make_parity_traces.py OUTPUT_DIR

Writes OUTPUT_DIR/step.csv and OUTPUT_DIR/mission.csv in the shared log format (docs/log_format.md),
using the standard scenarios with their default noise seeds. ctest runs this automatically.
"""
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

from auv.controller import Gains, VehicleController
from auv.interfaces import Measurement, Reference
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

def write_controller_cases(path, gains, n=1000, seed=11):
    """Single controller steps from a fresh controller at random states, with the given gains.
    Row: dt, eta(6), nu(6), ref(depth, heading, surge, sway), then the 6 outputs tau."""
    rng = np.random.default_rng(seed)
    with open(path, "w") as f:
        f.write("# controller cases: dt, eta x6, nu x6, ref x4, tau x6\n")
        for _ in range(n):
            dt = rng.uniform(0.005, 0.05)
            eta = np.array([rng.normal(0, 5), rng.normal(0, 5), rng.uniform(0, 5),
                            rng.uniform(-0.8, 0.8), rng.uniform(-0.8, 0.8), rng.uniform(-7, 7)])
            nu = rng.normal(size=6) * np.array([0.5, 0.5, 0.3, 0.3, 0.3, 0.5])
            ref = np.array([eta[2] + rng.choice([0.05, 0.25, 0.6, 2.0]) * rng.choice([-1, 1]),
                            rng.uniform(-7, 7), rng.uniform(-1, 1), rng.uniform(-1, 1)])
            tau = VehicleController(gains).update(
                Measurement(0.0, eta, nu), Reference(*ref), dt)
            row = [dt, *eta, *nu, *ref, *tau]
            f.write(",".join(repr(float(v)) for v in row) + "\n")


if __name__ == "__main__":
    if len(sys.argv) != 2:
        sys.exit(__doc__)
    out = Path(sys.argv[1])
    out.mkdir(parents=True, exist_ok=True)
    step_log, _ = run_step()
    write_log(out / "step.csv", step_log)
    mission_log, _, _, _ = run_mission(CURRENT, GUST)
    write_log(out / "mission.csv", mission_log)
    nofilter = Gains(heading_rate=None)  # heading filter disabled
    log, _ = run_step(gains=nofilter)
    write_log(out / "step_nofilter.csv", log)
    log, _, _, _ = run_mission(CURRENT, GUST, gains=nofilter)
    write_log(out / "mission_nofilter.csv", log)
    write_controller_cases(out / "controller_cases.csv", nofilter)
    write_controller_cases(out / "controller_cases_filter.csv", Gains())
    saturated = write_allocator_cases(out / "allocator_cases.csv")
    print(f"{saturated} of 2000 allocator cases saturate")
    print(f"wrote {out / 'step.csv'} ({len(step_log['t'])} rows) and {out / 'mission.csv'} ({len(mission_log['t'])} rows)")
