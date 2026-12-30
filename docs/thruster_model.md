# Plant thruster model: dead zone, breakout, asymmetric limits, lag

Added 2026-12-30. These imperfections exist in the **simulated vehicle only** (`ThrusterConfig`, passed as
`thrusters=` to `SimulatedVehicle`, `run_step`, `run_mission`). The controller and allocator still assume ideal,
symmetric +-40 N thrusters, so the mismatch is what is being tested. No C++ or parity code is touched. All
parameters default to "ideal", and default runs are bit-identical to before (checked, and tested).

## The map (`ThrusterConfig.plant_thrust`)

Command `u` [N] from the allocator, in this order:
1. clip to +-`max_thrust` (full scale, what the controller thinks it has);
2. if `dead_zone` or `breakout` is set: `|u| <= dead_zone` gives 0; above it, a straight line from `breakout` at the
   edge to full scale at full scale, so a full-scale command is still full-scale thrust;
3. clip to `-max_reverse ... max_forward` (what the thruster can really deliver; default `max_thrust`);
4. then the first-order lag, `time_constant` (default 0.15 s).

## Anchors (Blue Robotics T200, bollard thrust, quoted on vendor pages)

| Quantity | Value | Used as |
|---|---|---|
| Full-throttle forward / reverse, 16 V | 5.25 / 4.1 kgf (older listings 5.1 / 4.1) | 51.5 N / 40.2 N |
| Full-throttle forward / reverse, 12 V | 3.71 / 2.92 kgf (older listings 3.55 / 3.0) | 36.4 N / 28.6 N |
| ESC: stop at 1500 us, forward above 1525 us, reverse below 1475 us, range 1100-1900 us | +-25 of +-400 us | dead zone = 6.25 % of full scale = 2.5 N |
| Minimum thrust | 0.01-0.02 kgf | breakout 0.15 N |
| Lag | **not published** | 0.15 s assumption; run at 0.10, 0.15, 0.30 s |

I could not download the raw performance file from my environment, so these are datasheet figures, not a fit.
Two simplifications to know about: commanded thrust is treated as proportional to throttle, while the real
thrust-throttle curve is convex (small throttle gives much less than proportional thrust), and the Blue Robotics
BlueESC documents "no deadband" for its own I2C ESC. So the 2.5 N dead zone is a pessimistic case for that ESC and a
fair one for PWM ESCs with the 1475-1525 us band. Replace the numbers with your hardware's once it exists.

## Study (`experiments/thruster_study.py`, `results/thruster_study.json`)

4 conditions x 3 lags x 10 seeds, step and mission. The pass bar was written in the script before the first run.

| Condition (lag 0.15 s) | Peak tilt | Mission max cross-track | Depth error at end | Passes |
|---|---|---|---|---|
| ideal | 11.1 deg | 0.47 m | 0.003 m | yes |
| dead zone 2.5 N | 28.6 deg | 0.43 m | 0.003 m | **no** (tilt) |
| T200-like 16 V | 28.9 deg | 0.43 m | 0.003 m | **no** (tilt) |
| T200-like 12 V | 28.9 deg | 0.43 m | 0.003 m | **no** (tilt) |

Lag 0.10 and 0.30 s give the same picture (tilt 28.6 to 28.9 deg with a dead zone, 11.0 to 11.4 deg ideal; the only
lag effect seen is a rise in late roll/pitch peak-to-peak from 0.20 to 0.32 deg ideal). Heading overshoot stays at 4.9 to 5.5 %.

- **The dead zone breaks the attitude loop, nothing else.** A 1 Nm pitch torque asks each of the four vertical thrusters for
  2.08 N (`docs/thrusters.md`), so a 2.5 N dead zone swallows torques up to about 1.2 Nm: with kp = 4 N m/rad that is
  about 17 deg of tilt before the thrusters respond. Sweep, one seed of the mission: dead zone 0 / 0.5 / 1.0 / 1.5 / 2.5 N gives peak tilt
  10.8 / 16.9 / 22.6 / 27.6 / 28.2 deg. Depth, heading and cross-track stay fine (their forces are large).
- **The asymmetric limits do not matter here.** The mission's largest command is about 8 N and the step's about 32 N, so the 12 V
  limits (36.4 / 28.6 N) never clip anything. The 12 V and 16 V rows are identical for that reason. They would matter in a
  manoeuvre that demands more thrust; this study does not cover one.
- **Cross-track error gets a little better with a dead zone** (RMS 0.19 to 0.16 m). I have not found out why and do not
  claim a reason.
- **Lag 0.10 to 0.30 s changes little in these runs**, because the default loop is soft (the earlier attitude study showed lag matters for stiff loops).

## Does the roll/pitch integral handle the dead zone? (`experiments/deadzone_attitude_study.py`)

The exploratory runs above were followed by a pre-registered study (bar in the script's docstring, written before the first
run): 4 candidates (kp / kd / ki) x dead zones 0, 0.5, 1.0, 2.5 N x 10 seeds, thruster lag 0.15 s. A candidate is clean at a
dead zone if peak tilt is at most 15 deg, nothing else regresses, there is no limit cycle (late roll/pitch peak-to-peak at most
1 deg), and a pitch release from 10 deg settles (late |pitch| at most 0.5 deg at lag 0.15 s and 1.0 deg at 0.30 s). It is
acceptable only if clean at all four dead zones.

| Candidate | Peak tilt at dead zone 0 / 0.5 / 1.0 / 2.5 N | Late release at 0.30 s lag | Clean at 0 / 0.5 / 1.0 / 2.5 N |
|---|---|---|---|
| default PD 4 / 1.5 | 11.1 / 17.3 / 23.1 / 28.6 deg | 0.12 to 0.14 deg | yes / no / no / no |
| PID 4 / 1.5, ki 6 | 5.8 / 6.4 / 10.9 / 20.0 deg | 0.24 to 0.29 deg | yes / yes / yes / **no (tilt 20 deg)** |
| PID 8 / 2.1, ki 6 | 4.8 / 4.3 / 7.4 / 14.5 deg | 1.00 to 1.07 deg | no / no / no / yes |
| PID 8 / 2.1, ki 12 | 4.7 / 4.3 / 6.1 / 12.3 deg | 1.46 to 1.52 deg | no / no / no / no |

**Result: no candidate is acceptable by the bar.** The failures differ, and that matters for what to do next:
- PID 4 / 1.5 with ki 6 is clean up to a 1 N dead zone (tilt 10.9 deg) and fails only at 2.5 N (20 deg).
- PID 8 / 2.1 with ki 6 keeps tilt under 15 deg at every dead zone. It fails only the doubled-lag release (1.04 to 1.07 deg against the 1.0 deg
  limit; at 2.5 N it just passes), the same ringing it shows with no dead zone at all. That is a lag-robustness failure, not a dead-zone one.
- A faster integral (ki 12) rings more at doubled lag. Late roll/pitch peak-to-peak in the step run also rises with ki (0.22 to 0.49 deg), still below the 1 deg limit.
- Depth and heading are unaffected: cross-track maximum 0.43 to 0.47 m, depth error 0.003 m, heading overshoot 4.9 to 5.5 %.
- The default PD does not pass at any non-zero dead zone, as before.

Limits: the release test starts at rest, where the vehicle's own restoring moment levels it even when the PD is blind, so it measures ringing, not
dead-zone blindness (the PD shows 0.00 deg late amplitude at every dead zone); the tilt criterion carries that. Ten seeds, one lag for the
mission, the 2.5 N case is a pessimistic dead zone for ESCs without one, and the 15 deg and ringing limits are my choices. The defaults are unchanged.

## Next

By the pre-registered rule the integral alone is not enough at 2.5 N. Whether to go to dead-zone compensation in the allocator (which would touch the C++ allocator and its parity tests) is the open decision; it is not done.
