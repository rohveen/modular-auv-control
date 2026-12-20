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
