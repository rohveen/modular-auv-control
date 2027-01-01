# Water-relative velocity and current estimator

`auv/current_estimator.py`, added 2026-12-31. Python only (not ported to C++). Optional: nothing uses it unless it is passed in
(`estimator=` in `run_step`, `run_mission`, `auv.sim.run`; it fills `Measurement.v_rel`, which today only the Munk feedforward reads).

## Why

The plant's Munk moment, drag and Coriolis terms depend on the velocity relative to the water, `nu_r = nu - R^T v_c`. The vehicle measures
velocity over the ground (`nu`) and does not measure the current `v_c`. The Munk feedforward fed with ground velocity made the depth
step worse (`docs/munk_feedforward.md`), while with an oracle `nu_r` it removed the tilt.

## Method

A six-state EKF, `x = [v_r (body frame, 3), v_c (world frame, 3)]`.
- Process: `v_r_dot = M^-1 (tau - C(v_r, w) - D(v_r) - g(eta))`, the translational part of the plant model with the measured angular rate `w`
  and `tau` from the last thruster command through an assumed first-order lag (0.15 s) and the allocation matrix. `v_c` is a random walk.
- Measurement: `z = v_r + R^T v_c` (the measured body velocity, sigma 0.01 m/s).
- The model is the nominal one: nominal parameters and allocation, thruster lag assumed, no knowledge of thrust-gain errors or a dead zone.
- The thrust predicts how fast the vehicle moves through the water; the measured ground velocity minus that is the current.
- Tuning: `q_acc = 0.05` (model error), `q_cur = 0.05` (horizontal current random walk), `q_cur_z = 0.002` (vertical current: a prior that it is
  about zero). Chosen on development seeds 100-101 over a nominal plant and plants with thrust -20 %, drag +30 % and added mass +20 %,
  not on the study seeds. Smaller `q_acc` was better when the model is right and made no difference when thrust or drag is wrong.

## Accuracy (`experiments/estimator_study.py`, pass bar written before the first run)

Error = RMS of the estimate against the truth after start-up (mission t > 20 s, step t > 5 s); the baseline is using the ground velocity as
if it were relative to the water.

| | Estimator | Ground-velocity baseline |
|---|---|---|
| nominal mission, 10 seeds | 0.013 m/s (worst seed 0.017); current 0.014 | 0.185 |
| nominal step, 10 seeds | 0.020 m/s (worst seed 0.029) | 0.184 |
| Monte Carlo, 100 draws, median / worst | 0.086 / 0.162 | 0.186 median |
| mass, added mass, centre of buoyancy +-30 % / +-3 cm | 0.013 to 0.021 | 0.185 to 0.196 |
| drag -30 % / +30 % | 0.111 / 0.092 | 0.185 |
| thrust gain -30 % / +30 % | 0.136 / 0.088 | 0.185 |
| net buoyancy -4 N / +4 N | 0.141 / 0.144 | 0.185 |

**Round 1 did not pass, and neither does round 2.** Criteria: E1 to E3 (nominal accuracy) pass. E4 needs the estimator to beat the ground
baseline in at least 95 of 100 Monte Carlo draws and to be within 0.08 m/s in at least 90; E5 needs it to be no worse than the baseline in any of the
14 one-factor cases.
- Round 1 (same random-walk noise on all three current components): E4 and E5 fail. A wrong net buoyancy (+-4 N) was read as a vertical
  current and the estimate was worse than ground velocity (0.289 / 0.239 against 0.185); better than ground in only 86 of 100 draws, within 0.08 in 18.
- Round 2 (the small vertical-current noise, added **after** round 1 failed; the bar is unchanged): E5 passes, and the estimator beats the baseline in
  100 of 100 draws, but is within 0.08 m/s in only 40 of 100, so E4 still fails.
- Why: a filter that only sees ground velocity cannot tell a current from a wrong thrust gain, drag or buoyancy. The error
  from such a model error is 0.09 to 0.14 m/s here, which is 50 to 75 % of the baseline error and above the 0.08 target. This is a limit of the
  sensing, not something more filter tuning removes; a water-speed sensor, or a better-identified model, would.
- Round 1 is kept in `results/estimator_study_round1.json` (`python experiments/estimator_study.py 1`).

Limits: the simulator's current is a constant plus slow sinusoidal gusts, much smoother than real turbulence; the position measurement is not
used; one mission and one step; the 0.03 and 0.08 m/s limits are my choices.

## Effect on the Munk feedforward

See `docs/munk_feedforward.md` (round 2): with this estimator's `v_rel` the nominal tilt falls from 10.8 to 4.0 deg, but the pre-registered bar
is still not met (one criterion, by 0.3 to 0.5 deg in one case).
