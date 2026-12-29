# Model uncertainty: how much model error the controller can take

The controller and the guidance keep their default gains and never see the changes. Only the simulated
vehicle is perturbed, so each case asks: *the controller was designed for the nominal model; what does it do on a vehicle that is
different?* Everything here is reproducible with `python experiments/model_uncertainty.py` (about 11 minutes on two
cores); the numbers are in `results/model_uncertainty.json`.

![Waypoint tracking under model error](../results/model_uncertainty_tracking.png)
![Attitude under model error](../results/model_uncertainty_tilt.png)

## Method

Each case runs the standard 0.5 -> 2.5 m depth and 0 -> 60 deg heading step, and the standard four-waypoint mission with
0.18 m/s current and gusts, with the same noise seeds (0..19) as the other studies. Python backend.

**One factor at a time**, 4 levels each, 20 seeds per level (580 runs including the nominal vehicle):

| Factor | What changes | Levels |
|---|---|---|
| mass and inertia | `m` and the rigid-body inertia; the weight `W` is held fixed (net buoyancy is a separate factor) | -30, -15, +15, +30 % |
| added mass | all six added-mass terms | -30, -15, +15, +30 % |
| drag | linear and quadratic damping, all six axes | -30, -15, +15, +30 % |
| thrust, all thrusters | actual thrust = gain x commanded thrust, same gain on all 8 thrusters | -30, -15, +15, +30 % |
| net buoyancy | `B` changes by this much (nominal net buoyancy is +2 N) | -4, -2, +2, +4 N |
| centre of buoyancy, x | `r_b` x component (nominal 0) | -3, -1.5, +1.5, +3 cm |
| centre of buoyancy, y | `r_b` y component (nominal 0) | -3, -1.5, +1.5, +3 cm |

**Monte Carlo**, 100 draws with all parameters changed at once (independent and uniform): mass +-20 %, added mass +-30 %,
drag +-30 %, net buoyancy +-3 N, centre of buoyancy +-2 cm in x and y, and a separate thrust gain for each thruster between
0.85 and 1.15. One noise seed per draw.

**Pass criteria**, written down before the study was run. They are my choice, not a requirement of any vehicle: the mission
completes; the maximum cross-track error is under 1 m (the guidance's own waypoint switching radius); peak roll or pitch is
under 15 deg; the depth step overshoots by under 10 % and ends within 5 cm of its target.

## Results

Mean over 20 seeds, with the worst seed in brackets.

| Factor | Change | Pass | Max cross-track [m] | Peak roll/pitch [deg] | Depth overshoot [%] |
|---|---|---|---|---|---|
| nominal | 0 | 100 % | 0.46 (0.47) | 10.8 (11.1) | 0.39 (0.61) |
| mass and inertia | -30 % | 100 % | 0.45 (0.47) | 10.8 (11.0) | 0.45 (0.71) |
| mass and inertia | -15 % | 100 % | 0.46 (0.47) | 10.8 (11.1) | 0.43 (0.66) |
| mass and inertia | +15 % | 100 % | 0.46 (0.48) | 10.9 (11.1) | 0.36 (0.58) |
| mass and inertia | +30 % | 100 % | 0.46 (0.48) | 10.9 (11.2) | 0.33 (0.53) |
| added mass | -30 % | 100 % | 0.39 (0.41) | 5.0 (5.1) | 0.47 (0.72) |
| added mass | -15 % | 100 % | 0.43 (0.44) | 7.1 (7.4) | 0.44 (0.67) |
| added mass | +15 % | 0 % | 0.49 (0.51) | 16.8 (17.1) | 0.35 (0.55) |
| added mass | +30 % | 0 % | 0.53 (0.55) | 24.9 (25.3) | 0.31 (0.52) |
| drag (linear and quadratic) | -30 % | 100 % | 0.46 (0.47) | 11.3 (11.8) | 0.32 (0.55) |
| drag (linear and quadratic) | -15 % | 100 % | 0.46 (0.47) | 11.1 (11.5) | 0.36 (0.57) |
| drag (linear and quadratic) | +15 % | 100 % | 0.46 (0.47) | 10.7 (10.9) | 0.43 (0.66) |
| drag (linear and quadratic) | +30 % | 100 % | 0.46 (0.48) | 10.5 (10.7) | 0.46 (0.71) |
| thrust, all thrusters | -30 % | 0 % | 0.57 (0.58) | 20.0 (20.2) | 0.15 (0.21) |
| thrust, all thrusters | -15 % | 100 % | 0.50 (0.51) | 14.5 (14.8) | 0.23 (0.45) |
| thrust, all thrusters | +15 % | 100 % | 0.43 (0.44) | 8.6 (8.9) | 0.54 (0.76) |
| thrust, all thrusters | +30 % | 100 % | 0.40 (0.43) | 7.1 (7.4) | 0.65 (0.87) |
| net buoyancy | -4 N | 100 % | 0.46 (0.47) | 11.2 (11.5) | 2.61 (2.81) |
| net buoyancy | -2 N | 100 % | 0.46 (0.47) | 11.0 (11.3) | 1.43 (1.60) |
| net buoyancy | +2 N | 100 % | 0.46 (0.47) | 10.6 (10.9) | 0.14 (0.21) |
| net buoyancy | +4 N | 100 % | 0.46 (0.47) | 10.4 (10.7) | 0.11 (0.18) |
| centre of buoyancy ahead of CG | -3 cm | 0 % | 0.38 (0.39) | 45.7 (45.9) | 0.83 (1.00) |
| centre of buoyancy ahead of CG | -1.5 cm | 0 % | 0.43 (0.44) | 29.1 (29.3) | 0.54 (0.77) |
| centre of buoyancy ahead of CG | +1.5 cm | 0 % | 0.42 (0.44) | 37.5 (37.7) | 0.32 (0.50) |
| centre of buoyancy ahead of CG | +3 cm | 0 % | 0.42 (0.47) | 47.1 (47.2) | 0.39 (0.51) |
| centre of buoyancy starboard of CG | -3 cm | 0 % | 0.55 (0.57) | 30.0 (30.1) | 0.81 (0.94) |
| centre of buoyancy starboard of CG | -1.5 cm | 0 % | 0.46 (0.49) | 17.3 (17.5) | 0.51 (0.70) |
| centre of buoyancy starboard of CG | +1.5 cm | 0 % | 0.53 (0.55) | 16.6 (16.6) | 0.37 (0.59) |
| centre of buoyancy starboard of CG | +3 cm | 0 % | 0.66 (0.67) | 29.1 (29.2) | 0.45 (0.54) |

All 580 one-at-a-time missions completed.

Monte Carlo (100 draws): all missions completed; the maximum cross-track error was 0.46 m on average
(worst 0.75 m); the largest depth overshoot was 2.6 %; peak roll/pitch averaged 26 deg
(worst 46 deg). 87 of 100 draws broke the 15 deg tilt limit and 0 broke any other criterion, so the pass rate
(13 %) is the tilt criterion alone.

## What this shows

1. **Position, depth and heading tracking are robust to this much model error.** With every factor at +-30 % (or +-4 N, +-3 cm) the
   worst maximum cross-track error was 0.67 m, the depth step never overshot by more than 2.8 % (worst seed, in the sweeps), and every mission finished.
   The depth integrator absorbs net-buoyancy errors: at -4 N the overshoot grows from 0.4 % to 2.6 % but the steady-state error stays at 1 mm.
   The largest movements in tracking come from the sideways offset of the centre of buoyancy (+3 cm gives 0.66 m against 0.46 m), thrust gain (-30 % gives 0.57 m) and added mass (+30 % gives 0.53 m).
2. **Roll and pitch are the weak point, and the controller's attitude loop is why.** It is a PD loop with no integral term. A centre of buoyancy offset
   therefore leaves a steady tilt of (offset x buoyancy) / (kp + restoring stiffness). For 1.5 cm that is 1.72 N m over 6.30 N m/rad, about 15.7 deg;
   a single run (seed 1) settles at 15.2 deg pitch for a 1.5 cm x offset and 15.3 deg roll for a 1.5 cm y offset, so the small-angle estimate holds.
   The peaks in the table are larger (29-38 deg for 1.5 cm in x) because the mission's own pitch transient from point 3 adds to the steady tilt, or
   subtracts from it, depending on the sign. How large a real offset is depends on how carefully a vehicle is trimmed; I have no data for that. What the study
   shows is what this loop does with one: the tilt grows in proportion to the offset, and nothing removes it.
3. **The nominal vehicle is already close to the tilt limit.** The nominal mission peaks at 10.8 deg pitch (the step test peaks at 5.7 deg), a transient around
   t = 47 s (seed 1) while moving at about 0.44 m/s and changing depth at 0.15 m/s. Doubling the attitude kp to 8 cut that peak to 4.3 deg (kp 16: 5.2 deg),
   so it is limited by attitude stiffness. Its sensitivity to added mass (+30 % gives 25 deg, -30 % gives 5 deg) points to the added-mass coupling between surge and heave as the source;
   I did not isolate that. Because the 15 deg limit sits only 4 deg above the nominal peak, part of the failures in the table
   is the choice of limit: changing it after seeing the results would be tuning the test to the result, so it stays at 15 deg here.
4. **In the Monte Carlo, added mass matters most for tracking** (rank correlation with the maximum cross-track error: added mass +0.38,
   centre of buoyancy x -0.17, drag +0.08, mass -0.06, net buoyancy -0.02; with 100 draws, differences of a few hundredths are noise).

## What it does not show

- The perturbations are the same model structure with different numbers. An effect the model lacks (tether drag, waves, a thruster dead zone,
  sensor bias or latency, a flooded or failed thruster) is not covered; those belong to the next steps in the roadmap.
- The ranges are my choices for a BlueROV2-class vehicle, not an identification of any real one.
- One mission and one step test, python backend only, one seed per Monte Carlo draw. Interactions between parameters are covered only by the Monte Carlo.
- The controller gains were not re-tuned for any perturbed vehicle. A result of "tilt breaks the limit at 15 % extra added mass" is a statement about these default gains.

## What it suggests (not done yet)

Integral action on roll and pitch, or a much stiffer attitude loop, would remove the steady tilt from a centre-of-buoyancy offset. On a real vehicle the first line of defence is
physical trim. Either change touches the controller in both languages and its parity tests, so it is a separate decision, not part of this study.
