# Architecture

The stack follows the guidance, navigation and control (GNC) split used in marine robotics. Each part talks to the others only through small data objects, so any part can be replaced without touching the rest.

## Data flow (one control step)

```
 Vehicle (SimulatedVehicle now, real hardware later)
   |  read_state()
   v
 Measurement  (t, eta = position and angles, nu = velocities)
   |  run() swaps the measured depth for the Kalman estimate (auv/estimator.py)
   |
   +--> Guidance (LOS) -----> Reference (depth, heading, surge, sway)
   |                              |
   +-------> Controller <---------+      (cascaded PID; also uses the measurement as feedback)
                 |  tau: 6 forces and moments
                 v
             Allocator (pseudo-inverse + saturation scaling)
                 |  u: 8 thruster forces [N]
                 v
 Vehicle <-- send_thrust(u), then advance()
```

`run()` in `auv/sim.py` repeats this loop every time step and logs the results.

## GNC mapping

| Part | File | Status |
|---|---|---|
| Guidance: decides where to go (heading and speed from waypoints) | `auv/guidance.py` | done |
| Navigation: estimates where the vehicle is from noisy sensors | `auv/estimator.py` | depth only (2-state Kalman filter); everything else is read directly |
| Control: turns the reference into forces, then thruster commands | `auv/controller.py`, `auv/thrusters.py` | done |

Navigation is only partly built. `auv/estimator.py` holds a two-state Kalman filter (depth and depth rate). `run()` in `auv/sim.py` applies it to the depth measurement before guidance and the controller see it, through the optional `depth_filter` argument. Every other state is still read straight from the sensors, and the simulator still provides x/y position, which a low-cost vehicle will not have. A full estimator (an EKF over IMU, pressure and an optional DVL) is planned and will replace this one.

## The hardware boundary

`auv/interfaces.py` defines `VehicleInterface` with three methods: `read_state()`, `send_thrust()` and `advance()`. The simulator implements it today. A real vehicle driver (IMU, pressure sensor, motor controllers) would implement the same three methods later. Guidance, controller and allocator never import the simulator, so none of them needs to change.

## Files

| File | Role |
|---|---|
| `auv/vehicle.py` | 6-DOF dynamics, current, thruster lag, noisy sensors |
| `auv/thrusters.py` | 8-thruster geometry and allocation (see `docs/thrusters.md`) |
| `auv/controller.py` | depth, heading, attitude and speed loops |
| `auv/guidance.py` | line-of-sight waypoint following |
| `auv/frames.py` | rotation matrices and angle wrapping (see `docs/frames.md`) |
| `auv/estimator.py` | depth Kalman filter (depth and depth rate from a pressure reading) |
| `auv/sim.py` | closed-loop runner and metrics |
| `auv/scenarios.py` | the reference step and mission scenarios, with no plotting (shared by the demo, tests and experiments) |
| `run_demo.py` | runs the scenarios, writes plots and `metrics.json` |
| `experiments/` | reproducible studies: depth filter comparison, single-gain sweeps |
