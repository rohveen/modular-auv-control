# Thruster faults: injection, fault-aware allocation, and what it buys

Added 2027-01-01 (stage 1 of fault handling). Stage 2, detecting a fault from the data, is not done: here the allocator is told.

## What exists

- **Fault injection** (simulated vehicle only): `SimulatedVehicle(faults=[(time, thruster index, gain), ...])`. From that time the
  thruster delivers `gain` times the thrust (0 = dead, 0.5 = half strength), on top of `thrust_gain`. A later entry for the same thruster replaces an earlier one.
  `run_step` and `run_mission` take `faults=`.
- **Fault-aware allocation**: `allocate(tau, effectiveness)` in Python (`auv/thrusters.py`) and C++ (`cpp/src/allocator.cpp`, exposed by
  pybind11, `CppAllocator`). `effectiveness` is 0 or in [0.05, 2] per thruster, otherwise `ValueError` / `std::invalid_argument`.
  With `None` (the default) the original code path runs, so existing runs are unchanged.
- **What the allocator is told** (`fault_knowledge=` in `run_step` / `run_mission`): `"none"` (default, nothing) or `"oracle"` (the injected
  faults, exactly, from the moment they happen). The oracle is the best a detector could do; a real one has delay and errors.
  The told effectiveness is logged as `effectiveness` (extra array, not part of the auv-log v1 file).

## Authority after a failure

The allocation matrix `B` has rank 6. Remove any one column and the rank is still 6 (the smallest singular value of `B` is 0.24 with all eight, 0.236 without a horizontal thruster and 0.162 without a vertical one, so losing a vertical thruster weakens the weakest direction by about a third and the remaining thrusters work harder): the vehicle keeps full 6-DOF authority with seven
thrusters. Remove two from the same group (two horizontal, or two vertical) and the rank is 5: two vertical thrusters cannot give
independent heave, roll and pitch; two horizontal ones cannot give independent surge, sway and yaw. All 12 such pairs lose one degree of freedom.
Any pair from different groups keeps rank 6.

## Checks

24 Python tests (`tests/test_faults.py`): dead and weak thrusters, saturation direction, the lost degree of freedom, input validation, the
fault timing, default runs unchanged. 6 C++ unit tests, plus `AllocatorParity.RandomRequestsWithFailedAndWeakThrusters` (2000 random requests with random
effectiveness, including rank-losing pairs and saturation, within 1e-9 of Python; measured about 1e-12) and a Python/C++ closed-loop mission with a
failure at 20 s and a 40 % thruster at 40 s. Breaking the effectiveness scaling in C++ on purpose fails the parity test and a unit test.

## Study (`experiments/fault_study.py`, `results/fault_study.json`, bar in the script's docstring, written before the first run)

Step run with the fault from t = 0, mission with it from t = 10 s; default gains. Pass means all five criteria of the model-uncertainty study on every seed
(mission completed, cross-track under 1 m, peak roll/pitch under 15 deg, depth overshoot under 10 %, depth error under 5 cm).
Note that the whole-run tilt limit already includes the nominal run's 11 deg (the Munk moment), so a fault has to push it past 15.

| Fault | Allocator not told | Allocator told (oracle) |
|---|---|---|
| one horizontal thruster dead | H_FR and H_FL fail (cross-track 1.79 and 1.08 m); H_RR and H_RL pass (0.78, 0.37 m) | passes, 0.47 m |
| one vertical thruster dead | fails: tilt 36 to 41 deg | passes, tilt 11.1 deg, peak command 40 N |
| one horizontal thruster at 50 % | passes (cross-track 0.46 to 0.58 m) | passes |
| one vertical thruster at 50 % | fails: tilt 18 to 21 deg | passes, peak command 40 N |
| two thrusters from different groups dead (16 pairs) | not run | all 16 pass, tilt 10.9 deg |
| two horizontal thrusters dead (6 pairs) | not run | all fail: cross-track 1.4 to 3.4 m (a degree of freedom is lost) |
| two vertical thrusters dead (6 pairs) | not run | all fail: tilt 53 to 95 deg (attitude control is lost) |

**Bar result: passes** (G1: all 16 single-thruster cases with the oracle, 10 seeds each; G2: all 16 different-group pairs with the oracle, 5 seeds each).
What it means:
- An unaware vehicle survives a weak horizontal thruster and some dead horizontal ones, but not any vertical fault: the lost thruster's
  moment tilts the vehicle to 36 to 41 deg (dead) and 18 to 21 deg (50 %). Telling the allocator removes the tilt completely (back to the nominal 11 deg).
- The oracle's only visible cost is saturation: with a vertical thruster out, the other three reach the 40 N limit in the depth step (peak command 40 N against 31 N),
  so there is little spare thrust left. The step still passes because the allocator scales the whole request down to keep its direction; I did not look
  at how much slower the depth step becomes, and the depth overshoot and final error criteria do not measure that.
- The same-group pairs fail as expected from the rank: no allocation can do what the hardware cannot. What a controller should do then
  (drop the lost degree of freedom on purpose, surface, stop) is not built.

## Limits

- The oracle is exact and instant. The study says what knowing buys, not what a detector can deliver: detection delay, false alarms
  and misidentification are stage 2.
- Only dead and partially weak thrusters. A stuck thruster (frozen at a value), a reversed one, or an ESC that sometimes drops out is not modelled.
- One mission, one current, 5 to 10 seeds per case; the 1 m and 15 deg limits are my choices and were set before these results.
- The estimator and the Munk feedforward are off, as by default.
