# The C++ controller, line by line

`cpp/src/controller.cpp` is a direct translation of `VehicleController.update` in
`auv/controller.py`. The structure was kept identical on purpose, so you can read the two side by
side. Only the language differs.

## Python to C++

| Python (`auv/controller.py`) | C++ (`cpp/src/controller.cpp`) | Note |
|---|---|---|
| `@dataclass class Gains` with tuples | `struct Gains` with small structs `Pid`, `Pd`, `Pi` | Named fields (`g.depth.kp`) replace tuple indices (`g.depth[0]`). Units are in the comments, as in Python. |
| `heading_rate: float \| None` | `std::optional<double> heading_rate` | `std::nullopt` is Python's `None`. |
| `np.clip(x, -lim, lim)` | `std::clamp(x, -lim, lim)` | |
| `R @ v` | `R * v` | Eigen overloads `*` for matrix products. `@` and `*` are different things in NumPy; in Eigen `*` is the matrix product and `.cwiseProduct()` is element-wise. |
| `R.T @ v` | `R.transpose() * v` | |
| `meas.eta[3:]` | `meas.eta(3), meas.eta(4), meas.eta(5)` | Eigen indexes with `()`; `.head<3>()` / `.tail<3>()` take slices. |
| `np.concatenate([force, [k, m, n]])` | `tau << force, k, m, n;` | Comma initializer. |
| `(angle + pi) % (2 pi) - pi` | `fmod`, then add one period if negative | C++ `%` does not work on doubles, and `fmod` keeps the sign of its first argument; Python's `%` does not. |

## The roll and pitch integral

Added 2026-12-29 as an option (`attitude_ki`, default 0, which leaves the loop a PD). It is the same
conditional-integration pattern as depth and heading: each axis integrates `-ki * angle * dt` only
while its angle is inside `i_zone.attitude` (20 deg) and the integral is clamped to
`i_limit.attitude` (4 N m). Python keeps `i_roll`, `i_pitch`; C++ keeps `i_roll_`, `i_pitch_`; both are
cleared by `reset()`. In the pybind11 constructor, `i_limit` is now a 4-tuple (depth, heading,
attitude, speed) and `i_zone` a 3-tuple (depth, heading, attitude); `attitude_ki` is a new argument.

Checked by unit tests in both languages (the integral removes a steady offset, the clamp holds,
nothing winds up outside the zone, `reset()` clears it) and by `ControllerParity.AttitudeIntegralSequences`:
40 sequences of 300 steps with ki = 6, tilts from 3 to 40 deg, so both the zone and the clamp are
exercised. Mutation checks: scaling the clamp by 0.99 and doubling the zone each make the parity
test fail (the second also fails the unit test).

## The Munk feedforward

`Gains::munk_added` (empty by default) and `munk_limit` add `clamp(v*w*(Za-Ya))` to the roll command and `clamp(u*w*(Xa-Za))` to the
pitch command, mirroring Python line by line (same operation order, so the results agree to rounding). The pybind11 constructor
takes `munk_added` (3-tuple or `None`) and `munk_limit`; bad values raise `ValueError`. See `docs/munk_feedforward.md` for what it does and
why it is off by default.

## The heading filter

`cpp/src/heading_filter.cpp` ports `HeadingRefFilter` (written by hand by the project owner; the only
change made on review was moving the members behind `private:` and using `std::optional<double>`).
"None until the first update" becomes an empty `std::optional`. The controller owns one when
`Gains::heading_rate` has a value, exactly as in Python (default 50 deg/s, `std::nullopt` disables it).
The step is limited with an explicit `if` chain, not `std::clamp`: `std::clamp` is undefined
behaviour when its lower limit exceeds its upper limit, which is what a negative `dt` would produce.

## How the port is checked

The Python simulator logs what the controller was given and what it returned (`docs/log_format.md`).
The C++ controller is fed the same inputs row by row and must return the same force/torque. A
tolerance of 1e-9 is used; the measured difference is about 1e-14 (different libraries round the last
digit differently). Mutation checks done while writing it: using `R` instead of `R^T`, a wrong sign on
the depth derivative term, a changed integration zone, and removing the angle wrap each make the
parity tests fail.
