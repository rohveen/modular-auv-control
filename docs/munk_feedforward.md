# Munk-moment feedforward for roll and pitch

Added 2026-12-30 as an option, **off by default**, in Python and C++. Result in one line: it removes the nominal mission's
pitch peak (about 11 to 2.4 deg, one seed, noise off) but makes the depth-step run worse (5.7 to 11.1 deg), because the controller
only knows its velocity over the ground and the plant's Munk moment depends on its velocity relative to the water. It did not pass its bar,
so it stays off.

## What it does

The plant subtracts `v x (M v)` from the rotational equations, with `v` the body velocity relative to the water. For roll and pitch this
is `v*w*(Za - Ya)` and `u*w*(Xa - Za)`, where `Xa, Ya, Za` are the surge, sway and heave added masses (the rigid-body mass cancels in the
differences). The feedforward adds the same torque to the roll and pitch commands, using the measured body velocity:

    roll   += clamp( v*w*(Za - Ya), munk_limit )
    pitch  += clamp( u*w*(Xa - Za), munk_limit )

`Gains.munk_added = (5.5, 12.7, 14.57)` kg switches it on (`None` is off); `munk_limit` (default 1.5 N m) caps each term. Yaw has a
Munk moment too (`u*v*(Ya - Xa)`); it is not included, because the heading loop is not the one under study.
C++: `Gains::munk_added` (`std::optional<std::array<double,3>>`) and `munk_limit`; the pybind11 constructor takes both, and invalid values
(negative or non-finite limit, non-finite added mass) raise `ValueError` in both languages.

Checks: unit tests in both languages (off by default, equals the formula, equals the plant's own `v x M v` including sign, clamp,
input validation); `ControllerParity.RandomSingleStepsWithMunkFeedforward` (1000 random states, cap 0.8 N m so it is reached often);
closed-loop Python/C++ equivalence with it on. Mutation checks: swapping the sign of the roll difference, and widening the clamp by 1 %, each make the unit
and the parity tests fail.

## Study (`experiments/munk_study.py`, `results/munk_study.json`)

Four candidates (A default PD, B PD + feedforward, C PID 4 / 1.5 / ki 6, D PID + feedforward), 10 seeds nominal, 5 seeds per case, the same
100 Monte Carlo draws as before. The feedforward always assumes the nominal added masses, so a perturbed plant is a model error. The bar
was written in the script before the first run, and includes the heave and surge added-mass errors of +-30 %.
Peak roll/pitch in degrees (the larger of the step and mission runs):

| | A PD | B PD + FF | C PID | D PID + FF |
|---|---|---|---|---|
| nominal | 10.8 | 11.0 | 5.7 | 9.0 |
| heave added mass +30 % / -30 % | 34.2 / 4.5 | 10.6 / 11.5 | 6.2 / 4.4 | 9.0 / 9.7 |
| surge added mass +30 % / -30 % | 6.5 / 18.1 | 11.0 / 11.2 | 5.3 / 5.9 | 9.2 / 9.2 |
| all added masses +30 % / -30 % | 24.7 / 4.9 | 10.8 / 11.2 | 6.2 / 4.8 | 8.7 / 9.5 |
| centre of buoyancy x +3 / -3 cm | 47.1 / 45.7 | 36.6 / 35.6 | 45.2 / 41.7 | 26.8 / 32.2 |
| centre of buoyancy y +3 / -3 cm | 29.1 / 30.0 | 31.1 / 28.9 | 26.3 / 26.4 | 28.1 / 26.4 |
| thrust -30 % | 20.0 | 8.5 | 6.1 | 8.0 |
| Monte Carlo draws at or above 15 deg (of 100) | 87 | 79 | 37 | 36 |
| nominal with a 0.5 / 1.0 N dead zone | 17.3 / 23.1 | 10.9 / 10.5 | 6.4 / 10.9 | 8.9 / 8.7 |

**Neither feedforward candidate passes** (B fails criteria 1, 2 and 3, D fails 1, 2 and 3; criteria 4 to 6 pass for both).
- The nominal peak did not fall (B 11.0 against A 10.8), although the mission peak did. A single-seed diagnostic with noise off
  (`experiments/munk_oracle_check.py`): step / mission peaks are 5.7 / 11.0 deg without feedforward, 11.1 / 2.4 deg with it. The
  tilt metric takes the larger of the two, so the step run now sets it.
- Cause: with an **oracle** water-relative velocity the same feedforward gives 0.3 / 0.8 deg. In the step the vehicle moves at 0.12 m/s
  surge against a 0.15 m/s current, so its surge speed relative to the water is near zero or has the other sign, and the feedforward adds a
  torque of about 0.8 N m that the plant does not need. The model-error cases sit at 10 to 11 deg for the same reason: the step run
  decides them, not the added-mass error. So the added-mass sensitivity that the bar was meant to test is not what limited it; I did not get a clean
  reading of it, and I do not claim the feedforward is robust to +-30 % added-mass error.
- It does help in places: all dead-zone cases (B 10.9 / 10.5 against A 17.3 / 23.1), thrust -30 % (20.0 to 8.5 deg) and the
  centre-of-buoyancy x cases. These are side effects of a torque offset that happens to help there, not evidence that the feedforward is right.
- No regression in cross-track, depth, heading overshoot or thruster activity (criterion 5 passes for both).

## Round 2: fed by the estimator (`results/munk_study_estimated.json`)

The same bar, unchanged, with the feedforward fed by `auv/current_estimator.py` (`docs/current_estimator.md`) instead of the ground velocity
(`python experiments/munk_study.py estimated`; A and C are the round-1 results). Peak tilt in degrees:

| | A PD | B' PD + FF (est.) | C PID | D' PID + FF (est.) |
|---|---|---|---|---|
| nominal | 10.8 | 4.0 | 5.7 | 4.0 |
| heave added mass +30 % / -30 % | 34.2 / 4.5 | 4.6 / 4.8 | 6.2 / 4.4 | 4.6 / 4.9 |
| surge added mass +30 % / -30 % | 6.5 / 18.1 | 3.8 / 4.4 | 5.3 / 5.9 | 3.9 / 4.3 |
| all added masses +30 % / -30 % | 24.7 / 4.9 | 4.3 / 4.8 | 6.2 / 4.8 | 4.3 / 4.5 |
| centre of buoyancy x +3 / -3 cm | 47.1 / 45.7 | 36.2 / 30.5 | 45.2 / 41.7 | 32.2 / 26.5 |
| centre of buoyancy y +3 / -3 cm | 29.1 / 30.0 | 29.6 / 28.6 | 26.3 / 26.4 | 26.6 / 26.4 |
| thrust -30 % | 20.0 | 3.2 | 6.1 | 3.3 |
| Monte Carlo draws at or above 15 deg | 87 | 72 | 37 | 36 |
| nominal with a 0.5 / 1.0 N dead zone | 17.3 / 23.1 | 5.2 / 6.4 | 6.4 / 10.9 | 4.6 / 6.2 |

**Still not a pass by the letter of the bar, but only just.** Criteria 1 (nominal at most 5 deg), 3, 4, 5 and 6 pass for both. Criterion 2 (in every added-mass case:
at most 15 deg *and* no worse than the base) fails on one case: heave added mass -30 %, where B' gives 4.8 against A's 4.5 deg and D' gives
4.9 against C's 4.4 deg (the nominal feedforward over-compensates when the true heave added mass is smaller). Every other model-error case is
better than its base, the +30 % heave case from 34.2 to 4.6 deg, which was the reason for including it. Five seeds per case, so 0.3 to 0.5 deg is
within seed-to-seed spread; I am not treating it as a pass or changing the criterion after the fact. The centre-of-buoyancy cases
(26 to 36 deg) are unaffected: feedforward cannot cancel a static offset. Single seed, noise off: step / mission peak 3.5 / 0.7 deg with the estimated
velocity (ground velocity 11.1 / 2.4, oracle 0.3 / 0.8). Default stays off.

## What would make it work

A water-relative velocity estimate: a current estimator, in the roadmap's EKF step, or a sensor that gives water-track velocity.
Until the controller has one, the feedforward is wrong whenever the current is comparable to the vehicle's speed, which is most of the time at
the speeds here (0.5 m/s against a 0.18 m/s current). I did not tune a reduced feedforward gain or a speed gate after seeing this; that would be a new, separately
pre-registered round.

Limits: one current (0.15, -0.10, 0 m/s plus gusts) in all runs; 5 to 10 seeds; the 15 deg and 5 deg limits are my choices.
