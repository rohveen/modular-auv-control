# Devlog

Newest entries at the bottom. One short entry per working day.

## 2026-11-10 - Day 1

- Built the first version: 6-DOF simulator, 8-thruster allocator, cascaded PID, LOS guidance, 8 unit tests.
- Found and fixed two bugs: integrator windup on big steps (15% depth overshoot), and a missed waypoint switch when current pushed the vehicle 1.0 m off the path.
- Results with current, gusts and noise: depth step settles in 5 s with 0.4% overshoot; heading step settles in 7 s with 4.4% overshoot; waypoint mission cross-track RMS 0.22 m.
- Open issue: the simulator gives the controller x/y position, which cheap hardware will not have. Next big step is removing it and adding an estimator.
  
## 2026-11-12 - Day 3

- Added the CI badge to the README so test status is visible at a glance.
- Next: write docs/frames.md explaining the NED axes in my own words.

## 2026-11-14 - Day 5

- Added an AUV control glossary explaining added mass, LOS guidance, cross-track error, anti-windup and thruster saturation.

## 2026-11-16 - Day 7

- Added `docs/thrusters.md` (thruster layout and allocation) and `docs/architecture.md` (guidance, navigation, control structure and the hardware boundary).
- Investigated a pitch dip of about 5 degrees at the start of the depth step, seen in `results/step_response.png`. My first guess was unequal vertical thrust. A controlled experiment, run with Claude's help, showed that was wrong: with no current the four vertical thrusters push equally (about 30 N each) and pitch stays at exactly 0.
- The cause is the current. It gives the vehicle some forward speed relative to the water, and moving down fast then creates a pitching torque (the Munk moment, from the different added mass in surge and heave). Setting the two added masses equal removed the dip.
- Open: a roll dip of about 1.5 degrees remains. It is probably a similar sway-and-heave coupling, but I have not tested that. Next idea: check whether a higher pitch gain reduces the dip.

## 2026-11-19 - Day 10

- Ran a gain sensitivity sweep on the depth and heading controllers (each gain x0.5 and x2) on the step test.
- Depth and heading loops don't affect each other. Doubling depth kp settles in 2.4 s but saturates a thruster at 40 N.
- Heading kp x2 beat my baseline (1.9% overshoot, 1.5 s settling), so my heading gains were too conservative.
- Next: write this up in docs/tuning.md in my own words and try heading kp x2 as the new default.

## 2026-11-23 - Day 14

- Tested heading kp at 4.0, 6.0 and 8.0. A higher kp gave a faster, smoother heading step, but the waypoint mission tracked the path worse. I kept 4.0 as the default. Details are in docs/tuning.md.
- Next: label the plots with their scenario and add gridlines.

## 2026-11-28 - Day 16

Added a scalar Kalman filter for depth estimation in `auv/estimator.py`.
The filter runs a predict-update cycle each timestep, blending the noisy
sensor readings with a constant-depth process model using Q=0.001 and R=0.05.

Integrated the filter into `sim.run()` through an optional `depth_filter`
argument, allowing the controller to receive filtered depth estimates
instead of raw measurements. Raw depth is now logged separately so both
signals can be compared on the same plot.

To test the effect, sensor noise was temporarily increased to 0.15 m sigma.
Without filtering, settling time increased from ~5 s to 36 s due to noise
amplification in the PID derivative term. With filtering enabled at
realistic noise levels (0.01 m sigma), settling time holds at 4.46 s and
overshoot drops to 0.25%.

The step response plot now shows raw depth (faint blue) and filtered depth
(orange) on the same axes. In the settled region inside the ±2% band, the
raw signal shows visible measurement noise while the filtered line is
noticeably smoother.

Next: compare filter lag vs noise rejection at different Q/R ratios.

Correction (added 2026-12-18, entry above left as written): the "36 s vs 5 s" comparison used different
noise levels (0.15 m without the filter, 0.01 m with it), so it did not show what the filter does.
The like-for-like comparison is in the 2026-12-18 entry below.

## 2026-12-18 - Validation pass (roadmap step 1)

Checked the Python simulation against its own claims before building anything on it. Four bugs fixed, two
earlier claims corrected, all numbers re-measured over 20 noise seeds with the scripts in `experiments/`.

**Bugs fixed (each has a regression test)**
- The heading filter started from 0 deg instead of the measured heading. Starting at 90 deg and told to hold 90 deg, the vehicle swung to 50.3 deg; it now stays within 0.1 deg (480de3c).
- The step plot's "filtered depth" line was the true depth. `run()` now logs what the controller actually sees (`depth_est`) and the plot shows measured, estimated and true depth (480de3c).
- The guidance depth limiter hard-coded `dt = 0.02`, and the mission-complete branch skipped the limiter. It now takes `dt` from the measurement timestamps and both paths share one limiter (fe4e37c).
- `run_demo.py` passed `seed=None` to the step scenario, so every run produced different numbers. Defaults are fixed now: two runs give byte-identical `metrics.json`. The scenarios moved to `auv/scenarios.py` so the demo, tests and experiments share one definition.

**Depth filter re-evaluated** (`experiments/depth_filter_comparison.py`, 20 seeds, mean values; simulator depth noise 0.01 m)

| Variant | Depth estimate error (m) | ... while moving (m) | Settling (s) | Overshoot (%) | Vertical thrust jitter (N/step) |
|---|---|---|---|---|---|
| raw, no filter | 0.0100 | 0.0100 | 5.00 | 0.38 | 0.263 |
| scalar, r = 0.05 (the old demo setting) | 0.0237 | 0.0608 | 4.47 | 0.22 | 0.203 |
| scalar, r matched to the sensor | 0.0070 | 0.0087 | 4.95 | 0.37 | 0.221 |
| 2-state (depth + rate), r matched | 0.0049 | 0.0064 | 5.01 | 0.39 | 0.205 |

- The old filter used `r = 0.05` against a real sensor variance of `1e-4` (500 times too large). It lagged about 6 cm behind the true depth while moving, and its whole-run estimate error was worse than the raw measurement.
- Its better settling and overshoot were not an estimation benefit. Raising the depth kp with raw measurements and no filter gives the same kind of improvement, and more of it (kp 75 settles in 3.97 s with 0.18 % overshoot); the filter's lag acted like extra loop gain.
- The 2-state filter has half the raw estimate error, no lag in motion, and 22 % less thruster jitter, with step response unchanged. It replaced the scalar filter (b0bb28a).
- At 0.01 m noise the absolute gains are millimetres, because raw depth is already good. The case for the filter is a noisier real sensor and a vehicle with no velocity sensor: from depth alone the filter's rate estimate has 0.043 m/s RMS error against 0.353 m/s for differencing the raw depth (a one-off check, not in `experiments/`).

**The "36 s vs 5 s" claim, like for like** (`--noise-sweep`, raw against the 2-state filter with `r` set to the sensor variance, 20 seeds)

| Depth sensor noise | Estimate error raw -> filter (m) | Settling raw -> filter (s) | Vertical thrust jitter raw -> filter (N/step) |
|---|---|---|---|
| 0.01 m | 0.0100 -> 0.0049 | 5.00 -> 5.01 | 0.263 -> 0.205 |
| 0.05 m | 0.0498 -> 0.0181 | 5.02 -> 5.09 | 0.863 -> 0.218 |
| 0.15 m | 0.1494 -> 0.0439 | 12.9 -> 20.0 | 2.526 -> 0.248 |

The filter's real effect is noise rejection: at 0.15 m noise the estimate error falls 71 % and the thruster jitter 90 %. It does not improve settling time. At 0.15 m the settling time is erratic (standard deviation across seeds above 11 s for both rows), because it is the last time the true depth leaves a +/-0.04 m band, and noisy runs keep re-leaving it. The 36 s was a single run. The reason the filtered settling is longer at 0.15 m was not investigated.

**Heading reference filter: a claim corrected.** The commit message of f547582 said the filter reduced heading overshoot "from ~15%". No such measurement existed. Over 20 seeds the heading step overshoots 4.2 % without the filter and 5.3 % with it (50 deg/s), and settles in 7.0 s against 7.9 s. What the filter does is cut peak yaw torque by 83 % (4.1 to 0.7 N m) and improve the waypoint mission: cross-track RMS 0.225 to 0.192 m with current, 0.144 to 0.104 m without. 50 deg/s stays as the default on that evidence. Details in `docs/tuning.md`.

**Heading kp sweep re-run** on the current code (details in `docs/tuning.md`). The conclusion stands (a higher kp improves the step and worsens mission RMS), with two changes: the worst-case error with current improves slightly instead of worsening, and settling time falls smoothly instead of jumping. One of the two guessed causes is ruled out (it is not sensor noise: the same trend appears with noise off). The other is supported but not explained: most of the extra error is near the waypoint corners.

**Housekeeping**
- README regenerated from fresh results and its stale statements removed (no estimator; depth reference stepping at waypoints; test count).
- `docs/tuning.md` re-run; units comment added above every gain in `Gains`; `docs/architecture.md` updated for the estimator.
- `DAILY_TASKS.md` removed. Its open items are GitHub issues now.

Next: roadmap step 2, the C++ control core with parity tests. Depth-gain retuning and using the filter's rate estimate in the controller are open issues.

## 2026-12-22 - C++ control core (roadmap step 2)

Allocator, controller (with the heading reference filter) and line-of-sight guidance are ported to C++ (Eigen, CMake, GoogleTest), under `cpp/`. The heading filter was written by hand by the project owner and reviewed. Each piece is tested twice: C++ unit tests with hand-derived numbers, and parity tests that replay what the Python simulator logged (and, for the controller and allocator, random inputs, and for the guidance, random whole missions) and require the same output to 1e-9. The measured difference is about 1e-14. The standard scenarios never saturate a thruster, so the parity of the saturation scaling is tested on 2000 random requests instead; that gap was found by deliberately breaking the limit and seeing the first version of the test still pass. CI builds in Release and under AddressSanitizer + UBSan.

Last piece: a pybind11 module so that the Python simulator can run the C++ core (`backend="cpp"`). Over 20 seeds in three scenarios, the C++ and Python closed loops are the same loop: trajectories differ by at most 4e-15 m, every metric by rounding error only (`experiments/backend_comparison.py`, run in CI). No speed-up in simulation, as expected, since the simulator stays in Python.

Known limitation found on the way, in both implementations: `LOSGuidance` divides by the segment length, so a waypoint list with equal consecutive points can produce `NaN` references. See `docs/cpp_guidance.md`.

Next: roadmap step 3 (physical modelling, estimation, fault handling).

## 2026-12-26 - guidance input checks and the model-uncertainty study (roadmap step 3, first part)

**Guidance fix, both languages.** The `NaN` limitation recorded on 2026-12-22 is closed. Reproduced first: a leg with the same x-y as the point before it gave a `NaN` depth reference, and an empty waypoint list raised a bare `IndexError`. Now waypoints and parameters are validated at construction, and a depth-only leg is flown as a pure depth change (rules in `docs/cpp_guidance.md`). A mission that ends with a dive finishes at its depth, not just above its point. Tested with Python and C++ unit tests, 20 more randomised parity cases that contain such legs, and closed-loop tests with both backends. Breaking the new C++ code on purpose (dropping the stop-above-the-point rule, or the 3-D finish test) makes the unit and parity tests fail.

**Model-uncertainty study** (`experiments/model_uncertainty.py`, `docs/model_uncertainty.md`): 580 one-factor runs (7 factors, 4 levels, 20 seeds) and 100 Monte Carlo draws, with the pass criteria written down before running. Tracking and depth hold are robust; roll and pitch are not (PD attitude loop, no integral). Findings and what the study does not cover are in the doc. The 15 deg tilt limit was kept after seeing that the nominal mission peaks at 10.8 deg, because moving it after the fact would tune the test to the result.

`SimulatedVehicle` gained `thrust_gain` (per-thruster actual/commanded thrust, default 1, nominal runs unchanged bit for bit) and `run_step`/`run_mission` accept `params` and `thrust_gain`.

Next, in the agreed order: thruster model from data (dead zone, asymmetric thrust, lag), then estimation, then fault handling. Open decision: integral action on roll and pitch (touches both languages and the parity tests). Resolved on 2026-12-29, below.

## 2026-12-29 - attitude loop: cause of the 10.8 deg peak, and what gains can and cannot do

**Cause isolated.** The nominal pitch peak is a plateau of about 10 deg while surge is 0.47 m/s and heave 0.15 m/s, not a transient. Setting the surge and heave added masses equal brings it to 0.1 deg; each one on its own scales it (surge +30 % gives 6.5 deg, heave +30 % gives 34 deg); sway and rotational added mass do nothing. It is the Munk moment, proportional to u*w*(surge added mass - heave added mass), which a PD attitude loop with kp 4 N m/rad only partly resists. The simple estimate (0.62 N m) and the commanded torque (about 0.73 N m) agree in order of magnitude, not exactly.

**Study** (`experiments/attitude_study.py`, `docs/attitude_study.md`): eleven candidate loops, each on the nominal mission, six worst cases and the same 100 Monte Carlo draws, with a pitch-release test at two thruster lags. Bar 1 was written first. A stiffer PD (kp 24) passed it but rings against the 0.15 s thruster lag (analytic phase margin about 0 deg), so I added a ringing bar before running the PID candidates, and say so. No candidate passes both bars. PID at kp 4 does not clear bar 1 (the integral is too slow); PID at kp 8 to 12 clears the Monte Carlo and nominal criteria but misses the worst-case and doubled-lag ringing limits.

**Decision.** Defaults unchanged (PD 4 / 1.5, ki 0). The integral term is implemented in Python and C++ with unit, parity and mutation checks, and is available as an option. The tilt problem is not one that gains alone fix within the thruster lag; the next step is the thruster model, then feedforward of the Munk moment.

## 2026-12-30 - plant thruster model and its sensitivity

Dead zone, breakout, asymmetric forward/reverse limits and a lag parameter now exist in the simulated vehicle only (`ThrusterConfig`, `docs/thruster_model.md`); the controller, allocator and C++ code are unchanged, and default runs are bit-identical. 15 new tests. Study (`experiments/thruster_study.py`, bar written first): the dead zone, not the limits or the lag, is what matters. A dead zone makes the roll/pitch loop blind to torques the vertical thrusters would need under about 2.5 N each; the nominal peak tilt goes from 10.8 deg to 28.6 deg at 2.5 N and already to 16.9 deg at 0.5 N. The asymmetric limits never bind in these missions (largest command about 8 N in the mission, 32 N in the step). Exploratory only: the roll/pitch integral seems to help a lot here (3 seeds, 1 N dead zone: 22.7 to 10.4 deg). Next: pre-registered PD versus PID study over dead-zone sizes, then possibly dead-zone compensation in the allocator (would touch C++ parity).

## 2026-12-30 - PD versus PID under a dead zone (pre-registered)

`experiments/deadzone_attitude_study.py`: four attitude loops against dead zones of 0, 0.5, 1.0 and 2.5 N (10 seeds, bar written first, ringing check included). The default PD fails at every non-zero dead zone. PID 4 / 1.5 with ki 6 is clean up to 1 N and fails only at 2.5 N (tilt 20 deg). PID 8 / 2.1 with ki 6 keeps tilt under 15 deg everywhere and fails only the doubled-lag ringing check (1.04 to 1.07 deg), which it also fails with no dead zone. Nothing is acceptable by the bar, so the rule says plant-side integral action is not enough at 2.5 N; I did not start allocator compensation and the defaults are unchanged. The release test starts at rest and cannot see dead-zone blindness (documented).

## 2026-12-30 - Munk feedforward (pre-registered, did not pass)

Roll/pitch feedforward of the Munk moment, in Python and C++ (`munk_added`, `munk_limit`; off by default, default runs unchanged), with unit, parity, closed-loop and mutation checks. Pre-registered study (`experiments/munk_study.py`, heave and surge added-mass errors of +-30 % included): it does not pass. The mission peak falls (about 11 to 2.4 deg) but the depth-step peak rises (5.7 to 11.1 deg), so the nominal peak stays at 11 deg. Cause: the plant's Munk moment uses velocity relative to the water, the controller has velocity over the ground, and the current (0.15 m/s) is comparable to the speeds. With an oracle water-relative velocity the same feedforward gives 0.3 and 0.8 deg (`experiments/munk_oracle_check.py`). The added-mass-error cases were dominated by that, so robustness to added-mass error is untested in a meaningful way. The option stays off; the fix needs a water-relative velocity estimate (the EKF step).

## 2026-12-31 - water-relative velocity estimator; Munk feedforward re-tested

`auv/current_estimator.py`: a six-state EKF (relative velocity and current) driven by the commanded thrust and the nominal model, optional in the sim loop (`estimator=`), Python only. Pre-registered accuracy study (`experiments/estimator_study.py`): nominal error 0.013 m/s against 0.185 for the ground velocity (E1 to E3 pass), but model error (drag, thrust gain, net buoyancy of +-30 % / 4 N) leaves about 0.09 to 0.14 m/s because a filter that only sees ground velocity cannot tell a current from those. Round 1 failed E4 and E5 (net buoyancy was read as a vertical current); round 2 added a prior that the vertical current is near zero (after seeing round 1, bar unchanged): E5 passes, 100 of 100 Monte Carlo draws beat the baseline, but only 40 of 100 are within 0.08 m/s, so E4 still fails. Munk feedforward re-test with the estimator and the unchanged bar: nominal tilt 10.8 to 4.0 deg, +30 % heave added mass 34.2 to 4.6 deg, five of six criteria met; criterion 2 fails on one case (heave -30 %) by 0.3 to 0.5 deg. Reported as a fail by the bar; default stays off. The C++ controller refuses `v_rel` with the feedforward on (`NotImplementedError`) rather than silently using ground velocity.

## 2027-01-01 - fault handling, stage 1: thruster failures and fault-aware allocation

Fault injection in the simulated vehicle (`faults=[(time, index, gain)]`), per-thruster effectiveness in the allocator in Python and C++ (`allocate(tau, effectiveness)`, 0 or 0.05 to 2, default `None` takes the old path), fault-aware knowledge options in `run_step` and `run_mission` (`fault_knowledge="none" | "oracle"`). Geometry: any single thruster can fail with full 6-DOF authority kept; two from the same group lose a degree of freedom. Pre-registered study (`experiments/fault_study.py`): with the allocator told, every single failure (dead or 50 %, 8 thrusters) and every pair from different groups passes all five criteria; unaware, any vertical thruster fault fails (tilt 36 to 41 deg dead, 18 to 21 deg at 50 %) and two horizontal thrusters dead (H_FR, H_FL) break the cross-track criterion. Same-group pairs fail even when known. With a vertical thruster out the others saturate at 40 N in the depth step. The oracle is instant and exact, so detection (stage 2) is the next step. 68 C++ tests (6 new, with a 2000-case faulty-allocator parity test, mutation-checked).
