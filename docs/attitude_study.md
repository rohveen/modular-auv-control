# Attitude loop study

Question, from `docs/model_uncertainty.md`: the roll/pitch loop is the weak point (87 of 100 Monte
Carlo draws exceed 15 deg tilt, nominal peak 10.8 deg). Can different gains, or an integral term, fix
it without making anything else worse?

## Where the nominal 10.8 deg comes from

Three seeds, nominal mission, peak pitch. The peak is a plateau of about 10 deg at t of about 47 s while
surge is 0.47 m/s and heave 0.15 m/s.

| Change | Peak pitch |
|---|---|
| none | 10.8, 10.6, 10.9 deg |
| surge added mass set equal to heave (14.57 kg) | 0.1 deg |
| heave added mass set equal to surge (5.5 kg) | 0.2 to 0.3 deg |
| surge, sway and heave added mass all 5.5 kg | 0.1 deg |
| surge added mass +30 % only | 6.5 deg |
| heave added mass +30 % only | 34 deg |
| sway added mass +30 % only | 10.5 deg |
| rotational added mass +30 % only | unchanged |

This is the Munk moment, proportional to u*w*(surge added mass - heave added mass). A rough estimate
with ground velocities gives 0.62 N m; the controller commands about 0.73 N m. Same order, not an exact
balance (currents and the attitude of the body are ignored in the estimate).

## Method

Candidates: the default PD (kp 4, kd 1.5); PD with kp 12, 16, 24 and kd = 1.4*sqrt(kp*0.28); PID with kp 4 and
ki 1, 2, 4, 6 (round 2); PID with kp 8 / ki 6 and kp 12 / ki 4 and 8 (round 3). Each: nominal (10 seeds),
six worst cases (centre of buoyancy +-3 cm in x and y, added mass +30 %, thrust -30 %; 5 seeds), the same
100 Monte Carlo draws as the uncertainty study, and a pitch release from 10 deg at thruster lag 0.15 s and 0.30 s.

**Bar 1 (written before running):** every MC draw under 15 deg tilt, every worst case under 15 deg, the other
four criteria still met in the MC, nominal heading overshoot at most default + 2 points, cross-track RMS at most default + 0.01 m, peak thruster under 40 N.

**Bar 2 (added after kp 24 passed bar 1 while ringing, before any PID candidate was run):** bar 1, plus late
amplitude of the pitch release (last 3 s of 12 s) at most 0.2 deg at the normal lag and 0.5 deg at double lag, and mean thruster change per step in noise at most 1.5 times the default's.
I did not change bar 1; I added to it, and the original result is reported below.

## Results

| Candidate | Nominal tilt | Worst-case tilt | MC > 15 deg | MC max | Ring, 0.15 s | Ring, 0.30 s | Bar 1 | Bar 2 |
|---|---|---|---|---|---|---|---|---|
| default 4 / 1.5 | 10.8 | 47.1 | 87 | 45.8 | 0.00 | 0.13 | no | no |
| PD kp 12 | 4.0 | 20.5 | 0 | 14.9 | 0.02 | 1.68 | no | no |
| PD kp 16 | 3.5 | 15.3 | 0 | 12.3 | 0.10 | 2.49 | no | no |
| PD kp 24 | 2.9 | 11.5 | 0 | 9.7 | 0.77 | 3.78 | yes | no |
| PID kp 4, ki 1 / 2 / 4 / 6 | 5.7 | 46.8 / 46.5 / 45.8 / 45.2 | 57 / 51 / 44 / 37 | 24.0 / 22.3 / 19.9 / 19.4 | 0.14 / 0.06 / 0 / 0 | 0.26 / 0.20 / 0.22 / 0.29 | no | no |
| PID kp 8, ki 6 | 4.7 | 19.5 | 0 | 14.4 | 0.01 | 1.08 | no | no |
| PID kp 12, ki 4 | 4.0 | 16.1 | 0 | 13.2 | 0.07 | 1.91 | no | no |
| PID kp 12, ki 8 | 4.0 | 16.0 | 0 | 11.8 | 0.03 | 2.07 | no | no |

Heading overshoot (5.1 to 5.3 %), heading settling (about 7.9 s), cross-track RMS (0.192 to 0.194 m) and peak thruster (30.8 to 31.0 N) are the same for all candidates within the bar's margins.

## What this says

- Stiffening the PD works on tilt and breaks the margin: with thruster lag 0.15 s and no other delay, the analytic phase margin falls from 25 deg (kp 4) to 0.2 deg (kp 24), and the pitch release rings. Real thrusters and a real control loop add delay, so the margin would be worse on hardware.
- An integral at kp 4 barely moves the worst-case tilt: the integral is slow compared with the 12 to 47 deg transients and the zone stops it from acting in the large-tilt cases.
- PID at kp 8 to 12 removes the Monte Carlo failures with no ringing at the nominal lag, but misses bar 1 on the worst-case tilt (16 to 19.5 deg against 15) and rings 1 to 2 deg at double lag.
- No candidate passes both bars, so the default gains are unchanged. The integral term stays in the code, off by default, with `kp 8 / ki 6` as the best compromise if a vehicle needs it.
- Limits: the lag is modelled as first order with no delay or dead zone, the 15 deg and ringing limits are my choices, and 5 to 10 seeds per cell.

Next: the thruster model (dead zone, asymmetric thrust, lag) since the stability limit is set by it, then feedforward of the Munk moment, which attacks the cause instead of the symptom.
