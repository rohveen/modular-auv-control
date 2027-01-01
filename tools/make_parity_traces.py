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
from auv.guidance import LOSGuidance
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

def write_faulty_allocator_cases(path, n=2000, seed=17):
    """Random requests with random per-thruster effectiveness (0 = failed, else 0.05 to 1.5), including two failed thrusters
    of the same group (a lost degree of freedom) and saturating requests. Row: tau(6), effectiveness(8), thrusts(8)."""
    rng = np.random.default_rng(seed)
    cfg = ThrusterConfig()
    scale = rng.choice([1.0, 10.0, 60.0, 300.0], size=(n, 1))
    taus = rng.normal(size=(n, 6)) * scale * np.array([1, 1, 1, 0.1, 0.1, 0.1])
    with open(path, "w") as f:
        f.write("# faulty allocator cases: tau x6, effectiveness x8, u x8\n")
        for tau in taus:
            e = rng.choice([0.0, 0.05, 0.3, 0.7, 1.0, 1.5], size=8, p=[0.25, 0.1, 0.15, 0.15, 0.25, 0.1])
            f.write(",".join(repr(float(v)) for v in [*tau, *e, *cfg.allocate(tau, e)]) + "\n")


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


def write_attitude_sequences(path, gains, n_cases=40, n_steps=300, seed=13):
    """Multi-step sequences that exercise the roll/pitch integrator (state carried between steps).
    Tilts range from 3 to 40 deg and drift slowly, so some steps are inside the integration zone
    (20 deg) and some outside, and with a large ki the 4 N m clamp is reached in both signs.
    Row: case, dt, eta(6), nu(6), ref(4), then the 6 outputs tau."""
    rng = np.random.default_rng(seed)
    with open(path, "w") as f:
        f.write("# attitude sequences: case, dt, eta x6, nu x6, ref x4, tau x6\n")
        for case in range(n_cases):
            ctrl = VehicleController(gains)
            dt = rng.choice([0.01, 0.02, 0.05])
            tilt = rng.uniform(0.05, 0.7, size=2) * rng.choice([-1, 1], size=2)
            drift = rng.normal(0, 0.002, size=2)
            for _ in range(n_steps):
                tilt = tilt + drift + rng.normal(0, 0.005, size=2)
                eta = np.array([0.0, 0.0, 2.0, tilt[0], tilt[1], rng.uniform(-1, 1)])
                nu = rng.normal(size=6) * 0.05
                ref = np.array([2.0, 0.0, 0.0, 0.0])
                tau = ctrl.update(Measurement(0.0, eta, nu), Reference(*ref), dt)
                row = [case, dt, *eta, *nu, *ref, *tau]
                f.write(",".join(repr(float(v)) for v in row) + "\n")


def write_guidance_cases(path, n_cases=60, n_vertical=20, seed=5):
    """Synthetic measurement sequences with random missions, for the guidance parity test.

    Each case: 3-6 random waypoints, then a noisy walk along the path with random yaw, an
    occasional jump forward (so a segment is passed without getting close), timestamp gaps and
    repeated timestamps. The last n_vertical cases contain a leg that only changes depth (same x-y
    as the point before it: at the start, in the middle or at the end). The Python guidance's
    replies are recorded.
    Lines:  W,case,x,y,z   and   S,case,t,x,y,z,roll,pitch,yaw,depth,heading,surge,sway,done
    """
    rng = np.random.default_rng(seed)
    with open(path, "w") as f:
        f.write("# guidance cases\n")
        for case in range(n_cases + n_vertical):
            vertical = case >= n_cases
            while True:
                wps = [np.array([rng.uniform(-10, 10), rng.uniform(-10, 10), rng.uniform(0, 5)])
                       for _ in range(rng.integers(3, 7))]
                start = np.array([rng.uniform(-10, 10), rng.uniform(-10, 10), rng.uniform(0, 5)])
                if vertical:
                    # copy the x-y of the point before into one leg, with a different depth
                    where = int(rng.integers(0, len(wps)))
                    before = start if where == 0 else wps[where - 1]
                    wps[where] = np.array([before[0], before[1], rng.uniform(0, 5)])
                pts = [start, *wps]
                gaps = [np.linalg.norm(a[:2] - b[:2]) for a, b in zip(pts[:-1], pts[1:])]
                if sum(g < 1e-9 for g in gaps) == (1 if vertical else 0) and \
                        all(g > 3.0 for g in gaps if g >= 1e-9):
                    break
            for w in wps:
                f.write(f"W,{case},{float(w[0])!r},{float(w[1])!r},{float(w[2])!r}\n")
            guid = LOSGuidance([w.tolist() for w in wps])
            lengths = [np.linalg.norm(b - a) for a, b in zip(pts[:-1], pts[1:])]
            total = sum(lengths)
            s, t, after_done = 0.0, 0.0, 0
            for _ in range(600):
                # position at arc length s along the polyline (xy), z interpolated
                rem, k = s, 0
                while k < len(lengths) - 1 and rem > lengths[k]:
                    rem -= lengths[k]
                    k += 1
                u = min(rem / lengths[k], 1.0) if lengths[k] > 1e-9 else 1.0
                pos = pts[k] + (pts[k + 1] - pts[k]) * u
                pos = pos + np.array([rng.normal(0, 0.4), rng.normal(0, 0.4), rng.normal(0, 0.1)])
                eta = np.array([*pos, rng.uniform(-0.3, 0.3), rng.uniform(-0.3, 0.3), rng.uniform(-7, 7)])
                t += rng.choice([0.02, 0.02, 0.02, 0.1, 0.5, 0.0])
                ref, done = guid.update(Measurement(t, eta, np.zeros(6)))
                row = [t, *eta, ref.depth, ref.heading, ref.surge, ref.sway]
                f.write(f"S,{case}," + ",".join(repr(float(v)) for v in row) + f",{int(done)}\n")
                if done:
                    after_done += 1
                    if after_done >= 3:
                        break
                s = min(s + rng.uniform(0.0, 0.5) + (3.0 if rng.random() < 0.03 else 0.0), total + 1.0)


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
    write_log(out / "mission_still.csv", run_mission((0.0, 0.0, 0.0), 0.0, seed=3)[0])
    write_guidance_cases(out / "guidance_cases.csv")
    write_controller_cases(out / "controller_cases.csv", nofilter)
    write_controller_cases(out / "controller_cases_filter.csv", Gains())
    write_attitude_sequences(out / "attitude_sequences.csv", Gains(attitude_ki=6.0))
    write_faulty_allocator_cases(out / "allocator_cases_faulty.csv")
    write_controller_cases(out / "controller_cases_munk.csv", Gains(munk_added=(5.5, 12.7, 14.57), munk_limit=0.8))
    saturated = write_allocator_cases(out / "allocator_cases.csv")
    print(f"{saturated} of 2000 allocator cases saturate")
    print(f"wrote {out / 'step.csv'} ({len(step_log['t'])} rows) and {out / 'mission.csv'} ({len(mission_log['t'])} rows)")
