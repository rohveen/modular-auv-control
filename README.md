<p align="center">
  <img src="docs/assets/banner.png" alt="Modular AUV Control: guidance, navigation, control. A real simulated waypoint mission, top view." width="100%">
</p>

# modular-auv-control

![tests](https://github.com/rohveen/modular-auv-control/actions/workflows/tests.yml/badge.svg)
![status](https://img.shields.io/badge/status-simulation--stage-blue)
![C++17](https://img.shields.io/badge/C%2B%2B-17-00599C)
![Python](https://img.shields.io/badge/Python-3-3776AB)

A control stack for a small ROV/AUV, built simulation-first: a 6-DOF vehicle simulator in Python, and the
guidance, controller and thruster allocation in **both Python and C++**, checked against each other.
The control code never imports the simulator, so the same code is meant to drive a real vehicle later by
swapping one class (`VehicleInterface`).

> [!NOTE]
> This is a simulation-stage project. Every result below comes from simulation, and no hardware integration
> exists yet. See [Known limitations](#known-limitations-read-before-trusting-the-numbers).

<p align="center">
  <img src="docs/assets/mission.gif" alt="Animated top view of the simulated 32 m waypoint mission with current: the vehicle follows the square path through four waypoints while the cross-track error is shown live." width="540">
  <br>
  <sub>The logged standard mission (fixed seed, 0.18 m/s current + gusts + sensor noise), played at 5x speed.
  Regenerate with <code>python tools/make_readme_assets.py</code>.</sub>
</p>

## At a glance

| **0.192 m** | **20** | **≈ 1e-14** | **6-DOF** |
|:---:|:---:|:---:|:---:|
| mean cross-track RMS, 32 m mission with current (± 0.003 over seeds) | noise seeds per scenario | largest Python vs C++ difference in replay parity (tolerance 1e-9) | vehicle model, RK4 at 50 Hz |

## The system

![Guidance, controller, allocator and vehicle interface, with the depth Kalman filter in the feedback path and the Python/C++ status of each part](docs/assets/architecture.png)

Each part talks to the others only through small data objects, so any part can be replaced without touching
the rest. How the parts fit, what state each one keeps, and what is still missing:
[`docs/architecture.md`](docs/architecture.md).

## Results (simulation, 0.18 m/s current + gusts + sensor noise)

"Fixed seeds" is what `python run_demo.py` writes to `results/metrics.json`. "20 seeds" is the mean ± standard
deviation over 20 noise seeds from `experiments/gain_sweep.py`.

| Test | Fixed seeds | 20 seeds |
|---|---|---|
| Depth step 0.5 -> 2.5 m | rise 2.94 s, overshoot 0.40 %, settles in 4.98 s | rise 2.95 ± 0.01 s, overshoot 0.39 ± 0.07 %, settles in 5.01 ± 0.04 s |
| Heading step 0 -> 60 deg | rise 1.82 s, overshoot 5.32 %, settles in 7.90 s, 0.42 deg residual | rise 1.82 ± 0.01 s, overshoot 5.32 ± 0.09 %, settles in 7.91 ± 0.10 s, 0.41 ± 0.02 deg residual |
| 32 m waypoint mission with current | cross-track RMS 0.197 m (max 0.472 m) | RMS 0.192 ± 0.003 m (max 0.460 ± 0.008 m) |
| 32 m waypoint mission, no current | cross-track RMS 0.100 m (max 0.295 m) | RMS 0.104 ± 0.004 m |
| Peak roll/pitch during the step test | 5.7 deg | 5.77 ± 0.05 deg |

![step response](results/step_response.png)
![mission](results/waypoint_mission.png)

## Experimental findings

Details in `docs/tuning.md` and `docs/devlog.md`:
- **Depth filter.** The two-state filter halves the depth estimate error (0.0049 m against 0.0100 m raw), has no lag while the vehicle moves, and cuts vertical-thruster jitter by 22 %, without changing the step response. At the simulator's 0.01 m noise the absolute gain is small; the case for it is a noisier real sensor and a vehicle with no velocity sensor.
- **Heading reference filter.** It does not reduce heading-step overshoot (4.2 % without it, 5.3 % with). It cuts peak yaw torque by 83 % and improves the waypoint mission (cross-track RMS 0.225 -> 0.192 m with current, 0.144 -> 0.104 m without), which is why 50 deg/s is the default.
- **Heading kp.** A higher kp makes the step faster and smoother and the mission worse; the extra error is mostly at the waypoint corners. kp stays at 4.0.
- **Depth kp.** 60 is conservative: raising it settles the step faster until the vertical thrusters saturate at 40 N (kp 90 and above).
- **Model error** (`docs/model_uncertainty.md`, 680 runs). Mass, added mass, drag and thrust each changed by up to 30 %, net buoyancy by 4 N and the centre of buoyancy by 3 cm: every mission completed and the worst maximum cross-track error was 0.67 m (nominal 0.46 m). Attitude is the weak point. A 1.5 cm centre-of-buoyancy offset gives about 15 deg of steady tilt, and with all parameters drawn at once 87 of 100 runs broke a 15 deg tilt limit while none broke any tracking or depth criterion. The limit is my choice, and the nominal mission already peaks at 10.8 deg. **Attitude follow-up** (`docs/attitude_study.md`): the 10.8 deg is the Munk moment from the surge/heave added-mass difference (set the two equal and it drops to 0.1 deg). A stiffer PD or a PID can cut the tilt but the stiff PD rings against the 0.15 s thruster lag, and no candidate passed both pass bars, so the default gains are unchanged. The roll/pitch integral exists in Python and C++ (parity-tested) as an option, off by default. A Munk-moment feedforward (`docs/munk_feedforward.md`) also exists as an option and fixes the mission's pitch peak, but it needs the velocity relative to the water, which the controller does not have, so it makes the depth step worse and stays off. A model-based EKF (`docs/current_estimator.md`) supplies that velocity to within 0.013 m/s with the right model and 0.09 to 0.14 m/s when drag, thrust or buoyancy are 30 % (4 N) off (50 to 75 % of the ground-velocity error, which is not good enough for its own pass bar). Fed with it, the feedforward cuts the nominal tilt from 10.8 to 4.0 deg and meets five of six criteria; it stays off by default. **Thruster faults** (`docs/fault_handling.md`): the allocator can take per-thruster effectiveness (Python and C++, parity-tested) and any single thruster can fail without losing 6-DOF authority. When told about the failure, the vehicle passes every single-thruster case and every pair from different groups; when not told, any vertical thruster failure tilts it 36 to 41 deg. Detecting a fault from the data is not built yet. **Thruster model** (`docs/thruster_model.md`): a plant-side dead zone, breakout and asymmetric limits can be switched on. Only the dead zone matters in these missions: 2.5 N takes the nominal peak tilt from 11 to 29 deg, because small attitude torques then fall inside it. The lag (0.10 to 0.30 s) and the T200-like forward/reverse limits change almost nothing here.
- **Two claims were corrected** after being checked against the data (a "36 s" settling time and a "~15 %" overshoot reduction). The corrections are recorded in `docs/devlog.md`.

## Engineering implementation

| Component | Implementation | Code |
|---|---|---|
| Vehicle dynamics | 6-DOF Fossen-style: added mass, drag, restoring forces, ocean current, first-order thruster lag; RK4 at 50 Hz; noisy sensors | `auv/vehicle.py` |
| Thruster allocation | 8 thrusters (4 vectored horizontal + 4 vertical), min-norm pseudo-inverse, direction-preserving saturation | `auv/thrusters.py`, `cpp/src/allocator.cpp` |
| Controller | Cascaded PID: depth, heading, roll/pitch and body-speed loops; conditional-integration anti-windup; rate limit on the heading reference | `auv/controller.py`, `cpp/src/controller.cpp`, `cpp/src/heading_filter.cpp` |
| Guidance | Line-of-sight path following between 3-D waypoints, rate limit on the depth reference | `auv/guidance.py`, `cpp/src/guidance.cpp` |
| Estimation | Two-state Kalman filter (depth and depth rate) from a pressure reading; **Python only** | `auv/estimator.py` |
| Hardware boundary | `read_state()`, `send_thrust()`, `advance()` | `auv/interfaces.py` |
| Runner and scenarios | Closed-loop runner, step-response and cross-track metrics; the reference scenarios, shared by the demo, tests and experiments | `auv/sim.py`, `auv/scenarios.py` |
| Python and C++ together | pybind11 module and a `backend="python"` / `"cpp"` switch | `cpp/python/bindings.cpp`, `auv/backends.py` |
| Run log | One on-disk format for Python, C++ and (later) hardware runs, so they can be compared and replayed | `auv/logio.py`, `cpp/src/log.cpp`, `docs/log_format.md` |
| Tools and studies | Parity traces for the C++ tests, README images, depth-filter and gain studies, Python-vs-C++ comparison, model uncertainty | `tools/`, `experiments/` |

## Testing

| Layer | What it checks | Where |
|---|---|---|
| Python unit and scenario tests | Controller, guidance, filters, log format; documented performance numbers; replay of a controller and of guidance from a log alone | `tests/` |
| C++ unit tests | Each C++ piece against hand-derived numbers | `cpp/tests/test_*.cpp` |
| Parity tests | The C++ code replays what the Python simulator logged (and random inputs, including saturation and whole random missions) and must reproduce Python's output to 1e-9 (measured: about 1e-14) | `cpp/tests/parity_*.cpp`, `tools/make_parity_traces.py` |
| Closed-loop equivalence | The same scenario and noise seed run with each backend, 20 seeds | `tests/test_cpp_backend.py`, `experiments/backend_comparison.py` |
| Sanitizers | The C++ tests under AddressSanitizer and UBSan | CI |

## Run it

```bash
pip install -r requirements.txt
python -m pytest -q        # 34 tests (43 when the C++ module is built; 9 are skipped without it)
python run_demo.py         # writes results/*.png and results/metrics.json (fixed seeds, reproducible)
```

`python run_demo.py --no-noise` turns sensor noise off; `--seed N` uses one noise seed for every scenario.
Runs are exactly reproducible on one machine. Different machines can differ in the last digits (about 1e-15
relative, from floating-point library differences), so compare numbers to a tolerance, not byte for byte.
Each run also writes its full log to `results/*.csv` (not committed), in the format of `docs/log_format.md`.

### The C++ core

The C++ code (`cpp/`) is built and tested by GitHub Actions on every push, in Release and under
AddressSanitizer + UBSan, so nothing needs installing locally. To build it yourself (Linux, macOS, WSL,
Codespaces, or Windows with MSVC), see [`docs/cpp_build.md`](docs/cpp_build.md). Once the Python module is
built, the whole simulation can run with the C++ allocator, controller and guidance:

```bash
python run_demo.py --backend cpp
python experiments/backend_comparison.py     # 20 seeds, three scenarios, Python vs C++
```

Over 20 seeds the two backends give the same closed loop: logged positions differ by at most 4e-15 m and
every scenario metric agrees to rounding error. They are not faster in simulation (the simulator is Python
and dominates the run time); the point of the C++ core is that the same code can run on the vehicle.

## Known limitations (read before trusting the numbers)

- Vehicle parameters are BlueROV2-class approximations, not an identified model of any real vehicle. Added mass is diagonal, and the thrusters are a first-order lag with a symmetric force limit (no dead zone, no weaker reverse thrust).
- The controller is tested against the same model family it was tuned on. Good sim results show the design is sound, not that it will work on hardware. Each scenario is one trajectory, and the 20-seed spread covers only sensor noise. Model error is covered separately (`docs/model_uncertainty.md`) and only for the same model structure with different parameters: effects the model lacks (tether, waves, a thruster dead zone, sensor bias or latency) are not tested.
- Sensor noise is white and Gaussian: no bias, drift, latency, jitter or dropouts.
- The simulator provides x/y position and ground-referenced velocity (as a DVL + position fix would), and the depth loop uses the simulator's measured vertical velocity. A low-cost vehicle will not have these. The depth filter's own rate estimate could replace that velocity (about 0.043 m/s RMS error against truth), but the controller does not use it yet.
- Only depth is filtered, and the filter exists in Python only: **the C++ core has no estimator yet**, so a vehicle running the C++ core would need the filter ported (or a full estimator, below).
- There is no fixed-rate, real-time control loop yet. The simulator steps at 50 Hz and calls everything in turn.
- The heading step overshoots by about 5 %, and the heading and depth gains have been swept only in kp (and the heading rate limit), not in ki or kd.
- Roll and pitch are held by a PD loop with no integral term, so a centre-of-buoyancy offset leaves a steady tilt (about 15 deg for 1.5 cm), and the nominal mission already peaks at 10.8 deg pitch (`docs/model_uncertainty.md`).
- Guidance checks its input only when it is built (no waypoints, non-finite values, bad parameters), and a `NaN` in a measurement passes straight through to the references. A waypoint that only changes depth is flown, but one in the middle of a mission is flown during the next leg, not at the point (`docs/cpp_guidance.md`).

## Roadmap

1. **Fix and validate the Python simulation.** Done (see the 2026-12-18 devlog entry).
2. **C++ control core** with Eigen, CMake, GoogleTest and pybind11. Done: allocator, controller, heading filter and guidance, with parity tests and a closed-loop equivalence check (see `docs/cpp_build.md`).
3. **Improve, in this order:** physical modelling (first part done: the model-uncertainty study, `docs/model_uncertainty.md`), estimation (EKF over IMU, pressure and an optional DVL, so x/y position is not needed; then ported to C++), fault handling (thruster loss, saturation, current steps, sensor dropout).
4. **Interactive simulation dashboard** (planned, not a current focus).
5. **3D visualisation**, only if justified.

Hardware is a separate track, starting after step 3 or earlier if project deadlines require it: `RealVehicle(VehicleInterface)` for the target board, a fixed-rate control loop, and a tethered pool test with a kill switch.

## Documentation

[`docs/architecture.md`](docs/architecture.md) (design), [`docs/tuning.md`](docs/tuning.md) (gain sweeps),
[`docs/devlog.md`](docs/devlog.md) (what was tried, including corrections),
[`docs/model_uncertainty.md`](docs/model_uncertainty.md) (robustness to model error),
[`docs/log_format.md`](docs/log_format.md), [`docs/cpp_build.md`](docs/cpp_build.md),
[`docs/cpp_controller.md`](docs/cpp_controller.md), [`docs/cpp_guidance.md`](docs/cpp_guidance.md),
[`docs/frames.md`](docs/frames.md), [`docs/thrusters.md`](docs/thrusters.md), [`docs/glossary.md`](docs/glossary.md).
