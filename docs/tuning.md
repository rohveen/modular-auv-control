# Gain tuning

Every number on this page comes from `experiments/gain_sweep.py`: 20 noise seeds per value, mean ± standard deviation across seeds, in the standard scenarios (0.18 m/s current, gusts, sensor noise). Everything not being swept stays at the defaults in `auv/controller.py` and `auv/scenarios.py`.

This page was re-run on 2026-12-17 on the current code (2-state depth filter, heading reference rate limit, depth reference rate limit). The first version (2026-11-23) was one run per value on the earlier controller; where the old conclusions changed, that is said below.

Reproduce:

```
python experiments/gain_sweep.py heading_kp 4 6 8
python experiments/gain_sweep.py heading_rate 0 30 50 80      # deg/s, 0 = filter off
python experiments/gain_sweep.py depth_kp 60 75 90 120
python experiments/gain_sweep.py depth_kp 60 75 90 --no-filter
```

## Heading kp (default 4.0)

| Heading kp | Rise (s) | Overshoot (%) | Settling (s) | Residual (deg) | Mission RMS, current (m) | Mission max, current (m) | Mission RMS, no current (m) |
|---|---|---|---|---|---|---|---|
| 4.0 (default) | 1.82 ± 0.01 | 5.32 ± 0.09 | 7.91 ± 0.10 | 0.41 ± 0.02 | 0.192 ± 0.003 | 0.460 ± 0.008 | 0.104 ± 0.004 |
| 6.0 | 1.42 ± 0.01 | 3.67 ± 0.08 | 6.82 ± 0.14 | 0.22 ± 0.02 | 0.197 ± 0.004 | 0.418 ± 0.014 | 0.126 ± 0.005 |
| 8.0 | 1.22 ± 0.00 | 3.02 ± 0.08 | 5.97 ± 0.22 | 0.11 ± 0.02 | 0.206 ± 0.005 | 0.427 ± 0.022 | 0.143 ± 0.006 |

What the data shows:
- A higher heading kp makes the 60 deg step faster and smoother: overshoot 5.3 → 3.7 → 3.0 %, settling 7.9 → 6.8 → 6.0 s, residual error 0.41 → 0.22 → 0.11 deg. Peak roll/pitch barely moves (5.8, 5.6, 5.6 deg).
- Mission tracking gets worse in RMS terms: with current +3 % at kp 6 and +7 % at kp 8; without current +21 % and +37 %. The +21 % and +37 % are many standard errors of the mean (std / sqrt(20), about 0.001 m); the +3 % is small, about four of them.
- The worst-case cross-track error with current gets slightly better (0.460 → 0.418 → 0.427 m). The first version of this page reported it getting worse (+19 %); that was a single run, and single-run maxima are noisy.
- The depth loop does not interact with it: peak thruster command is identical for all three values.
- Settling time now falls smoothly (7.9, 6.8, 6.0 s). The first version had 7.12, 5.34 and 1.48 s; the 1.48 s value does not appear in the 20-seed data, and the controller has changed since, so there is no way to say which change removed it.

Why does a faster heading loop hurt path tracking? The first version of this page guessed two causes. One-off checks (not in `experiments/`) on the standard mission:
- *Higher kp amplifies sensor noise*: not the cause. With sensor noise switched off, the same trend appears: no-current RMS 0.093, 0.115, 0.130 m for kp 4, 6, 8, and with current 0.184, 0.188, 0.195 m.
- *The vehicle swings through the waypoint corners*: supported, mechanism not identified. With no noise and no current, 52 % of the squared cross-track error occurs within 2.5 m of a corner at kp 4, and 69 % at kp 8. RMS error near corners is 0.099 m (kp 4) against 0.160 m (kp 8); on the straights it is 0.088 m against 0.099 m.

**Decision: kp stays at 4.0.** Tracking the path is the main job of the vehicle, and kp 6 already costs 21 % RMS without current for a step improvement the mission does not use.

## Heading reference rate limit (default 50 deg/s)

`HeadingRefFilter` limits how fast the heading reference may move. `heading_rate = 0` below means the filter is off.

| Rate (deg/s) | Rise (s) | Overshoot (%) | Settling (s) | Peak yaw torque (N m) | Mission RMS, current (m) | Mission max, current (m) | Mission RMS, no current (m) |
|---|---|---|---|---|---|---|---|
| off | 1.64 ± 0.01 | 4.23 ± 0.11 | 6.97 ± 0.10 | 4.14 ± 0.02 | 0.225 ± 0.003 | 0.492 ± 0.011 | 0.144 ± 0.004 |
| 30 | 2.02 ± 0.01 | 7.80 ± 0.19 | 9.26 ± 0.08 | 0.38 ± 0.01 | 0.215 ± 0.005 | 0.557 ± 0.017 | 0.093 ± 0.003 |
| 50 (default) | 1.82 ± 0.01 | 5.32 ± 0.09 | 7.91 ± 0.10 | 0.70 ± 0.02 | 0.192 ± 0.003 | 0.460 ± 0.008 | 0.104 ± 0.004 |
| 80 | 1.71 ± 0.01 | 4.82 ± 0.10 | 7.51 ± 0.10 | 1.10 ± 0.03 | 0.206 ± 0.003 | 0.470 ± 0.009 | 0.120 ± 0.005 |

What the data shows:
- **The filter does not reduce overshoot on a heading step.** It makes the step slower and slightly worse (overshoot 4.2 % off, 5.3 % at 50 deg/s; settling 7.0 s off, 7.9 s at 50 deg/s). The commit message of f547582 said overshoot dropped "from ~15%" with the filter; no measurement behind that figure exists, and the data above (and the Day 1 devlog figure of 4.4 % before the filter existed) contradict it.
- **What it does do:** it cuts peak yaw torque by about 83 % at 50 deg/s (4.1 → 0.7 N m), and it improves the waypoint mission, where the LOS heading reference jumps at corners. Cross-track RMS falls from 0.225 to 0.192 m with current (-15 %) and from 0.144 to 0.104 m without (-28 %).
- 50 deg/s has the best with-current mission result of the four values; 30 deg/s is better without current (0.093 m) but is clearly slower on a step and worse than 50 deg/s with current (0.215 m).

**Decision: keep 50 deg/s**, justified by the mission and the actuator load, not by step overshoot. Set `Gains.heading_rate = None` to switch the filter off.

Not reproduced here: the 2026-12-06 exploration of heading kd and rate limits (30, 50, 70, 75, 80 deg/s) used single unseeded runs. Its direction agrees with the table above.

## Depth kp (default 60.0)

| Depth kp | Rise (s) | Overshoot (%) | Settling (s) | Peak thruster (N) |
|---|---|---|---|---|
| 60 (default) | 2.95 ± 0.01 | 0.39 ± 0.07 | 5.01 ± 0.04 | 30.7 ± 0.2 |
| 75 | 2.34 ± 0.00 | 0.18 ± 0.04 | 3.99 ± 0.02 | 38.2 ± 0.2 |
| 90 | 1.95 ± 0.01 | 0.15 ± 0.03 | 3.29 ± 0.02 | 40.0 ± 0.0 (saturated) |
| 120 | 1.49 ± 0.01 | 0.13 ± 0.05 | 2.46 ± 0.01 | 40.0 ± 0.0 (saturated) |

- Raising depth kp settles the step faster with less overshoot, until the vertical thrusters hit their 40 N limit (kp 90 and above). The default of 60 is on the slow side of that trade-off.
- The mission cross-track numbers are identical for every depth kp (0.192 / 0.460 / 0.104 m), so the depth loop does not affect path tracking.
- Same sweep with raw depth (no filter): kp 60, 75, 90 settle in 5.00, 3.97 and 3.26 s, with overshoot 0.38, 0.18 and 0.14 %. The matched 2-state filter makes no difference to the step response.
- The old depth filter (r = 0.05, about 500 times too large for the simulator's noise) settled the kp 60 step in 4.47 s with 0.22 % overshoot, which looked like an improvement from filtering. It is the same direction of change as raising the gain: the filter's lag acted like extra loop gain, while its depth estimate was worse than the raw measurement. See `docs/devlog.md`.

**Decision: leave kp at 60 for now.** A better depth kp is a tuning decision that depends on how much saturation is acceptable, and the vertical dynamics will change when the physical model is improved. Tracked in a GitHub issue.

## What is not known yet
- The mechanism behind the corner errors at higher heading kp (lookahead distance and heading kd have not been varied).
- Ki and kd of every loop have not been swept; only kp, and the heading reference rate.
- All results are for one vehicle model that is not validated against a real vehicle, so the numbers show relative behaviour, not what hardware will do.
