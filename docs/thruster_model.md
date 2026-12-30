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

## Exploratory, not a result yet

With a 1.0 N dead zone and 3 seeds of the mission, peak tilt was 22.6 to 22.9 deg for the default loop,
10.3 to 10.5 deg for PID kp 4 / ki 6 and 7.0 deg for PID kp 8 / ki 6. So the integral term, rejected as a fix for the Munk
tilt alone, does help once there is a dead zone. This was not pre-registered, used one dead-zone size and 3 seeds,
and says nothing yet about ringing. It is the reason to run the next study, not a reason to change defaults.

## Next

A pre-registered study of PD against PID at several dead-zone sizes, with the ringing check. The alternative (or addition) is
compensating the dead zone in the allocator, which would touch the C++ allocator and its parity tests; I would ask before doing that.
