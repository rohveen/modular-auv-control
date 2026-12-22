# modular-auv-control

![tests](https://github.com/rohveen/modular-auv-control/actions/workflows/tests.yml/badge.svg)

A hardware-agnostic control stack for a small ROV/AUV, built simulation-first.
The same controller, guidance and thruster-allocation code is meant to drive a real vehicle later by swapping one class.

```
Guidance (LOS waypoints)
        |
        v
Controller (cascaded PID)  <--  depth Kalman filter (depth + rate)
        |
        v
Allocator (tau -> 8 thrusters)
        |
        v
VehicleInterface
   |-- SimulatedVehicle (done)
   `-- RealVehicle      (hardware track)
```

## Run it

```bash
pip install -r requirements.txt
python -m pytest -q        # 20 tests
python run_demo.py         # writes results/*.png and results/metrics.json (fixed seeds, reproducible)
```

`python run_demo.py --no-noise` turns sensor noise off; `--seed N` uses one noise seed for every scenario.
Runs are exactly reproducible on one machine. Different machines can differ in the last digits (about 1e-15 relative, from floating-point library differences), so compare numbers to a tolerance, not byte for byte. Each run also writes its full log to `results/*.csv` (not committed) in the format described in `docs/log_format.md`.
The studies behind the tuning and estimator decisions are in `experiments/` (see below).

## What is in here

| File | Role |
|---|---|
| `auv/vehicle.py` | 6-DOF Fossen-style dynamics (added mass, drag, restoring forces, ocean current, thruster lag), RK4, noisy sensors |
| `auv/thrusters.py` | 8-thruster (4 vectored horizontal + 4 vertical) geometry, min-norm allocation with direction-preserving saturation |
| `auv/controller.py` | Depth, heading, roll/pitch and body-speed loops, conditional-integration anti-windup, rate limit on the heading reference |
| `auv/guidance.py` | Line-of-sight path following between 3-D waypoints, with a rate limit on the depth reference |
| `auv/estimator.py` | Two-state Kalman filter (depth and depth rate) from a pressure reading |
| `auv/interfaces.py` | **The hardware boundary**: `read_state()`, `send_thrust()`, `advance()` |
| `auv/sim.py` | Closed-loop runner, step-response and cross-track metrics |
| `auv/backends.py` | Switch between the Python and the C++ control core (`backend="python"` / `"cpp"`) |
| `cpp/` | The C++ control core (allocator, controller, heading filter, guidance), its tests and the pybind11 module; see `docs/cpp_build.md` |
| `auv/logio.py` | Run log in one shared on-disk format (`docs/log_format.md`) so Python, C++ and hardware runs can be compared and replayed |
| `auv/scenarios.py` | The reference step and mission scenarios (no plotting), shared by the demo, the tests and the experiments |
| `experiments/` | Reproducible studies: depth filter comparison, single-gain sweeps |

## Results (simulation, 0.18 m/s current + gusts + sensor noise)

"Fixed seeds" is what `python run_demo.py` writes to `results/metrics.json`. "20 seeds" is the mean ± standard deviation over 20 noise seeds from `experiments/gain_sweep.py`.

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

## Known limitations (read before trusting the numbers)

- Vehicle parameters are BlueROV2-class approximations, not an identified model of any real vehicle.
- The controller is tested against the same model family it was tuned on. Good sim results show the design is sound, not that it will work on hardware.
- The simulator provides x/y position and ground-referenced velocity (as a DVL + position fix would), and the depth loop uses the simulator's measured vertical velocity. A low-cost vehicle will not have these. The depth filter's own rate estimate could replace that velocity (about 0.043 m/s RMS error against truth), but the controller does not use it yet.
- Only depth is filtered. Everything else is read directly from the (noisy) sensors; there is no full state estimator yet.
- The heading step overshoots by about 5 %, and the heading and depth gains have been swept only in kp (and the heading rate limit), not in ki or kd.
- Each scenario is one trajectory with one vehicle model. The 20-seed spread only covers sensor noise, not model error.

## Roadmap

1. **Fix and validate the Python simulation** (done: see the 2026-12-18 devlog entry).
2. **C++ control core** (allocator, controller, guidance) with Eigen, CMake, GoogleTest and pybind11 (done: see `docs/cpp_build.md`). Python keeps the dynamics, scenarios and plots. Parity tests check that both implementations give the same outputs; `backend="cpp"` runs the whole simulation with the C++ core and agrees with the Python one over 20 seeds. One log format (same fields and units) for both backends.
3. **Improve, in this order:** physical modelling, estimation (EKF over IMU, pressure and an optional DVL, so x/y position is not needed), fault handling (thruster loss, saturation, current steps, sensor dropout).
4. **Interactive simulation dashboard** (planned, not a current focus).
5. **3D visualisation**, only if justified.

Hardware is a separate track, starting after step 3 or earlier if project deadlines require it: `RealVehicle(VehicleInterface)` for the target board, a fixed-rate control loop, and a tethered pool test with a kill switch.
