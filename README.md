# modular-auv-control

![tests](https://github.com/rohveen/modular-auv-control/actions/workflows/tests.yml/badge.svg)

A control stack for a small ROV/AUV, built simulation-first: a 6-DOF vehicle simulator in Python, and the
guidance, controller and thruster allocation in **both Python and C++**, checked against each other.
The control code never imports the simulator, so the same code is meant to drive a real vehicle later by
swapping one class (`VehicleInterface`). The hardware track has not started; everything below is simulation.

```
Guidance (line of sight to 3-D waypoints)
        |  Reference: depth, heading, surge, sway
        v
Controller (cascaded PID)  <--  Measurement (depth replaced by the Kalman estimate)
        |  tau: 3 forces + 3 moments
        v
Allocator (tau -> 8 thruster forces, scaled down together on saturation)
        |
        v
VehicleInterface
   |-- SimulatedVehicle  (done)
   `-- RealVehicle       (hardware track)
```

How the parts fit, what state each one keeps, and what is still missing: [`docs/architecture.md`](docs/architecture.md).

## Run it

```bash
pip install -r requirements.txt
python -m pytest -q        # 25 tests (32 when the C++ module is built)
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

## What is in here

| Path | Role |
|---|---|
| `auv/vehicle.py` | 6-DOF Fossen-style dynamics (added mass, drag, restoring forces, ocean current, thruster lag), RK4, noisy sensors |
| `auv/thrusters.py` | 8-thruster (4 vectored horizontal + 4 vertical) geometry, min-norm allocation with direction-preserving saturation |
| `auv/controller.py` | Depth, heading, roll/pitch and body-speed loops, conditional-integration anti-windup, rate limit on the heading reference |
| `auv/guidance.py` | Line-of-sight path following between 3-D waypoints, with a rate limit on the depth reference |
| `auv/estimator.py` | Two-state Kalman filter (depth and depth rate) from a pressure reading |
| `auv/interfaces.py` | **The hardware boundary**: `read_state()`, `send_thrust()`, `advance()` |
| `auv/sim.py` | Closed-loop runner, step-response and cross-track metrics |
| `auv/scenarios.py` | The reference step and mission scenarios (no plotting), shared by the demo, the tests and the experiments |
| `auv/backends.py` | Chooses the Python or the C++ control core (`backend="python"` / `"cpp"`) |
| `auv/logio.py` | Run log in one on-disk format (`docs/log_format.md`) so Python, C++ and hardware runs can be compared and replayed |
| `cpp/` | The C++ control core (allocator, controller, heading filter, guidance), its unit and parity tests, and the pybind11 module |
| `tools/` | `make_parity_traces.py`: writes the Python logs that the C++ parity tests replay |
| `experiments/` | Reproducible studies: depth filter comparison, single-gain sweeps, Python-vs-C++ comparison |
| `tests/` | Python tests |

More documentation: [`docs/architecture.md`](docs/architecture.md) (design), [`docs/tuning.md`](docs/tuning.md)
(gain sweeps), [`docs/devlog.md`](docs/devlog.md) (what was tried, including corrections),
[`docs/log_format.md`](docs/log_format.md), [`docs/cpp_build.md`](docs/cpp_build.md),
[`docs/cpp_controller.md`](docs/cpp_controller.md), [`docs/cpp_guidance.md`](docs/cpp_guidance.md),
[`docs/frames.md`](docs/frames.md), [`docs/thrusters.md`](docs/thrusters.md), [`docs/glossary.md`](docs/glossary.md).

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

What the experiments found (details in `docs/tuning.md` and `docs/devlog.md`):
- **Depth filter.** The two-state filter halves the depth estimate error (0.0049 m against 0.0100 m raw), has no lag while the vehicle moves, and cuts vertical-thruster jitter by 22 %, without changing the step response. At the simulator's 0.01 m noise the absolute gain is small; the case for it is a noisier real sensor and a vehicle with no velocity sensor.
- **Heading reference filter.** It does not reduce heading-step overshoot (4.2 % without it, 5.3 % with). It cuts peak yaw torque by 83 % and improves the waypoint mission (cross-track RMS 0.225 -> 0.192 m with current, 0.144 -> 0.104 m without), which is why 50 deg/s is the default.
- **Heading kp.** A higher kp makes the step faster and smoother and the mission worse; the extra error is mostly at the waypoint corners. kp stays at 4.0.
- **Depth kp.** 60 is conservative: raising it settles the step faster until the vertical thrusters saturate at 40 N (kp 90 and above).
- **Two claims were corrected** after being checked against the data (a "36 s" settling time and a "~15 %" overshoot reduction). The corrections are recorded in `docs/devlog.md`.

## Testing

| Layer | What it checks | Where |
|---|---|---|
| Python unit and scenario tests | Controller, guidance, filters, log format; documented performance numbers; replay of a controller and of guidance from a log alone | `tests/` |
| C++ unit tests | Each C++ piece against hand-derived numbers | `cpp/tests/test_*.cpp` |
| Parity tests | The C++ code replays what the Python simulator logged (and random inputs, including saturation and whole random missions) and must reproduce Python's output to 1e-9 (measured: about 1e-14) | `cpp/tests/parity_*.cpp`, `tools/make_parity_traces.py` |
| Closed-loop equivalence | The same scenario and noise seed run with each backend, 20 seeds | `tests/test_cpp_backend.py`, `experiments/backend_comparison.py` |
| Sanitizers | The C++ tests under AddressSanitizer and UBSan | CI |

## Known limitations (read before trusting the numbers)

- Vehicle parameters are BlueROV2-class approximations, not an identified model of any real vehicle. Added mass is diagonal, and the thrusters are a first-order lag with a symmetric force limit (no dead zone, no weaker reverse thrust).
- The controller is tested against the same model family it was tuned on. Good sim results show the design is sound, not that it will work on hardware. Each scenario is one trajectory with one vehicle model, and the 20-seed spread covers only sensor noise, not model error (parameter errors, current changes).
- Sensor noise is white and Gaussian: no bias, drift, latency, jitter or dropouts.
- The simulator provides x/y position and ground-referenced velocity (as a DVL + position fix would), and the depth loop uses the simulator's measured vertical velocity. A low-cost vehicle will not have these. The depth filter's own rate estimate could replace that velocity (about 0.043 m/s RMS error against truth), but the controller does not use it yet.
- Only depth is filtered, and the filter exists in Python only: **the C++ core has no estimator yet**, so a vehicle running the C++ core would need the filter ported (or a full estimator, below).
- There is no fixed-rate, real-time control loop yet. The simulator steps at 50 Hz and calls everything in turn.
- The heading step overshoots by about 5 %, and the heading and depth gains have been swept only in kp (and the heading rate limit), not in ki or kd.
- `LOSGuidance` (both languages) divides by the segment length, so equal consecutive waypoints can produce `NaN` references. Waypoint lists should not contain duplicates (see `docs/cpp_guidance.md`).

## Roadmap

1. **Fix and validate the Python simulation.** Done (see the 2026-12-18 devlog entry).
2. **C++ control core** with Eigen, CMake, GoogleTest and pybind11. Done: allocator, controller, heading filter and guidance, with parity tests and a closed-loop equivalence check (see `docs/cpp_build.md`).
3. **Improve, in this order:** physical modelling, estimation (EKF over IMU, pressure and an optional DVL, so x/y position is not needed; then ported to C++), fault handling (thruster loss, saturation, current steps, sensor dropout).
4. **Interactive simulation dashboard** (planned, not a current focus).
5. **3D visualisation**, only if justified.

Hardware is a separate track, starting after step 3 or earlier if project deadlines require it: `RealVehicle(VehicleInterface)` for the target board, a fixed-rate control loop, and a tethered pool test with a kill switch.
