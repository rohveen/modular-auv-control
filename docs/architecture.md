# Architecture

The stack follows the guidance, navigation and control (GNC) split used in marine robotics. The parts talk
to each other only through a few small data objects, so any part can be replaced without touching the rest.
Three rules keep it that way:

1. **The control code never imports the simulator.** Guidance, controller, allocator and estimator take
   plain numbers in and give plain numbers out. The simulator reaches them only through `VehicleInterface`.
2. **Everything a controller needs is in one object, and everything it produces is in two.** A run can be
   replayed from a log (see "One log format" below).
3. **There are two implementations of the control core (Python and C++), and tests keep them equal.**

## Data flow (one control step)

```
 Vehicle (SimulatedVehicle now, real hardware later)
   |  read_state()
   v
 Measurement  (t, eta = position and angles, nu = body velocities and rates)
   |  run() replaces the measured depth by the Kalman estimate (auv/estimator.py)
   |
   +--> Guidance (LOS) ------> Reference (depth, heading, surge, sway)
   |                               |
   +-------> Controller <----------+     (cascaded PID; the measurement is also its feedback)
                 |  tau: 6 generalized forces and moments (N, N m)
                 v
             Allocator (pseudo-inverse, then saturation scaling)
                 |  u: 8 thruster forces (N)
                 v
 Vehicle <-- send_thrust(u), then advance()
```

`run()` in `auv/sim.py` repeats this loop at a fixed step (`dt = 0.02 s`, 50 Hz) and logs every step. In
order: read the state, filter the depth, ask guidance for a reference, run the controller, allocate, send,
log, advance the vehicle. The reference that guidance returns is computed from the *filtered* measurement,
the same one the controller sees.

## The data contracts

| Object | Content | Units and frame |
|---|---|---|
| `Measurement` | `t`; `eta` = x, y, z, roll, pitch, yaw; `nu` = u, v, w, p, q, r | s; m and rad in the world NED frame (z is depth, positive down); m/s and rad/s in the body frame |
| `Reference` | `depth`, `heading`, `surge`, `sway` | m (positive down); rad; m/s and m/s in the body frame |
| `tau` | X, Y, Z force, K, M, N moment | N and N m, body frame, about the centre of gravity |
| `u` | thrust per thruster, order `H_FR, H_FL, H_RR, H_RL, V_FR, V_FL, V_RR, V_RL` | N; positive pushes along the thruster's arrow (`docs/thrusters.md`) |

Frames and angle conventions: `docs/frames.md`. The same quantities, with the same units and column names,
form the run log (`docs/log_format.md`).

## What each part knows, and what it remembers

| Part | File (Python / C++) | State it keeps | Cleared by |
|---|---|---|---|
| Allocator | `auv/thrusters.py` / `cpp/src/allocator.cpp` | none (pseudo-inverse of the geometry matrix, computed once) | n/a |
| Controller | `auv/controller.py` / `cpp/src/controller.cpp` | four integrators (depth, heading, surge, sway) | `reset()` |
| Heading reference filter | `auv/controller.py` / `cpp/src/heading_filter.cpp` | the filtered heading; empty until the first update, then starts from the *measured* heading | `reset()` |
| Guidance | `auv/guidance.py` / `cpp/src/guidance.cpp` | the path (start point + waypoints), the current segment, the last heading, the last depth reference, the last timestamp | a new object |
| Depth Kalman filter | `auv/estimator.py` (Python only) | depth, depth rate and their covariance | `reset()` |

All of them are plain functions of (state, input), so a run is deterministic for a given input sequence.
That is what makes replay and parity testing possible.

### Time

The controller receives `dt` from its caller on every step. Guidance does not: it derives its step from the
difference between consecutive `Measurement.t` values (clamped at 0), because its only time-dependent part
is the depth reference rate limit, and that limit should hold for whatever loop rate the vehicle runs at. The
Kalman filter also receives `dt` from its caller. On a real vehicle the loop will supply both from one clock.

## GNC mapping

| Part | Status |
|---|---|
| Guidance: where to go (heading and speed from waypoints) | done, Python and C++ |
| Navigation: where the vehicle is, from noisy sensors | depth only (two-state Kalman filter, Python only); everything else is read straight from the sensors |
| Control: references to forces, forces to thruster commands | done, Python and C++ |

Navigation is the thin part. The simulator still provides x/y position and ground-referenced velocity, which
a low-cost vehicle will not have. A full estimator (an EKF over IMU, pressure and an optional DVL) is on the
roadmap and will replace the depth filter.

## The hardware boundary

`auv/interfaces.py` defines `VehicleInterface` with three methods: `read_state()`, `send_thrust()` and
`advance()` (in simulation, integrate one step; on hardware, wait for the next control tick). The simulator
implements it today. A real vehicle driver (IMU, pressure sensor, motor controllers) would implement the same
three methods. Nothing in guidance, controller or allocator imports the simulator, so none of them changes.

## Two implementations, one behaviour

```
 Python:   Simulator + scenarios + plots + estimator  -->  Guidance, Controller, Allocator (Python)
                                                       \
                                                        +-> or the same three in C++ (pybind11 module)
 C++:      Guidance, Controller (+ heading filter), Allocator, log reader   <-- runs on the vehicle later
```

| Component | Python | C++ |
|---|---|---|
| Vehicle dynamics, sensors, scenarios, plots | yes | no (not needed on the vehicle) |
| Depth Kalman filter | yes | **not yet** |
| Allocator, controller, heading filter, guidance | yes | yes |
| Log writer / reader | writer and reader | reader |

`auv/backends.py` wraps the C++ classes (through `auv._auv_cpp`) so that they have the same interface as the
Python ones. The scenarios take `backend="python"` or `backend="cpp"`, and the simulator does not know which
one it is driving.

How the two are kept equal (`docs/cpp_build.md`):

1. **Unit tests** on each C++ piece with hand-derived numbers.
2. **Replay parity.** The Python simulator logs what each part was given and returned. The C++ code is fed
   the same inputs and must give the same outputs to 1e-9 (measured: about 1e-14). The standard
   scenarios never saturate a thruster and reach only some guidance branches, so random inputs and random
   whole missions cover the rest.
3. **Closed-loop equivalence.** The same scenario and noise seed with each backend, 20 seeds: trajectories
   and metrics agree to rounding error. Closed loops are compared this way, by metrics, and not by
   demanding identical trajectories, because tiny differences are amplified over a long run in general
   (here they were not).

The tolerance reflects that the last digits legitimately differ between platforms and libraries.

## One log format

`docs/log_format.md` (`auv-log v1`) is the only on-disk format for a run. Python writes and reads it
(`auv/logio.py`), C++ reads it (`cpp/src/log.cpp`), and a hardware run is meant to write it. Both readers
reject a file whose version or column list differs, so the two sides cannot drift apart silently.

## Extension points

| Planned work | Where it plugs in | What it needs |
|---|---|---|
| `RealVehicle` | implements `VehicleInterface` | A fixed-rate loop that supplies `dt` and timestamps, a kill switch, the C++ core (and its estimator) on the target board |
| Full state estimator (EKF) | replaces the depth filter in the loop; produces the `Measurement` the controller sees | A port to C++, and sensor models in the simulator (IMU bias, DVL dropout) to test it |
| Thruster failure and saturation handling | the allocator, which takes the geometry matrix: a failed thruster is a zeroed column, and the pseudo-inverse is recomputed | A fault flag in the interface and tests of what the controller does when forces become unreachable |
| Fault studies | the simulator parameters (`VehicleParams`, `ThrusterConfig`, `SimulatedVehicle(thrust_gain=...)`) and the scenarios | Experiments in `experiments/`, same 20-seed method; the model-uncertainty study (`docs/model_uncertainty.md`) is the template |

## Known design weaknesses

These are real, and they are where the next work should look:

- **The estimator is invoked by the runner, not by the control core.** `run()` applies the depth filter
  before guidance and the controller. A hardware loop has to repeat that order, and the C++ core does not
  contain the filter. When the EKF is built it should be a component of the control core (in both languages),
  not a step of the simulator's runner.
- **`Measurement` is the simulator's idea of a sensor reading.** It carries x/y position and body velocities,
  which a low-cost vehicle does not measure. The controller's depth derivative term uses the measured vertical
  velocity from it.
- **`dt` has two sources** (the caller for the controller and filter, timestamps for guidance). They agree in
  the simulator and need a single clock on hardware.
- **Guidance checks its input only at construction** (no waypoints, non-finite values, bad parameters). A `NaN` in
  a measurement passes straight through to the references. A depth-only segment is handled (see
  `docs/cpp_guidance.md`), but a vertical leg in the middle of a mission is flown during the next leg, not at the point.
- **The log carries simulator ground truth** (`true_*` columns) that a hardware run cannot fill, and does
  not log guidance's `done` flag.

## Files

| File | Role |
|---|---|
| `auv/interfaces.py` | the hardware boundary, `Measurement` and `Reference` |
| `auv/vehicle.py` | 6-DOF dynamics, current, thruster lag, noisy sensors |
| `auv/thrusters.py` | 8-thruster geometry and allocation (see `docs/thrusters.md`) |
| `auv/controller.py` | depth, heading, attitude and speed loops, heading reference filter |
| `auv/guidance.py` | line-of-sight waypoint following |
| `auv/estimator.py` | depth Kalman filter |
| `auv/frames.py` | rotation matrices and angle wrapping (see `docs/frames.md`) |
| `auv/sim.py` | closed-loop runner and metrics |
| `auv/scenarios.py` | the reference step and mission scenarios, with no plotting (shared by the demo, tests and experiments) |
| `auv/backends.py` | selects the Python or the C++ control core |
| `auv/logio.py` | run log writer and reader |
| `cpp/` | the C++ control core, its tests and the pybind11 module (`docs/cpp_build.md`) |
| `tools/make_parity_traces.py` | writes the Python logs that the C++ parity tests replay |
| `tools/make_readme_assets.py` | draws the README banner, the architecture diagram and the mission animation from the real simulation run (`docs/assets/`) |
| `run_demo.py` | runs the scenarios, writes plots and `metrics.json` |
| `experiments/` | reproducible studies: depth filter, single-gain sweeps, Python-vs-C++ comparison, model uncertainty |
