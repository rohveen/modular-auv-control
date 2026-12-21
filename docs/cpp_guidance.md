# The C++ guidance, line by line

`cpp/src/guidance.cpp` ports `LOSGuidance` in `auv/guidance.py`. As with the controller, the structure
is kept identical so the two can be read side by side.

## Python to C++

| Python | C++ | Note |
|---|---|---|
| `self.waypoints = [np.array(w) ...]` (a list of arrays) | `std::vector<Vec3> waypoints_` | A `std::vector` is a growable array that owns its elements; `Vec3` is a fixed three-number Eigen vector. |
| `self.path = None` until the first update | `std::vector<Vec3> path_`, empty until the first update | "Not started yet" is `path_.empty()`. |
| `self.i` | `std::size_t segment_` | `size_t` is the unsigned type used for indices. |
| `self.last_z_d = None`, `self.last_t = None` | `std::optional<double>` | Same idea as in the heading filter. |
| `np.vstack([pos, *self.waypoints])` | `path_.push_back(pos); path_.insert(path_.end(), waypoints_.begin(), waypoints_.end());` | The start point first, then all waypoints. |
| `while True: ... continue / break / return` | `for (;;) { ... continue; / break; / return ...; }` | Same control flow. |
| `return Reference(...), True` | `return GuidanceOutput{ref, done}` | A small struct replaces the tuple. |
| `np.clip(x, lo, hi)` | `std::clamp(x, lo, hi)` | The limits here are always ordered: `dt` is clamped to be at least 0 and the constructor rejects a negative `max_depth_rate`. |

## Behaviour worth knowing

* The step size for the depth rate limit comes from the measurement timestamps. Equal or backward
  timestamps give a step of 0, so the depth reference holds.
* The path starts where the vehicle is at the first update, and a first update that is already within
  the finish radius of the last waypoint returns `done` at once, holding the vehicle's own heading. Its depth reference is the final waypoint depth directly, because the
  depth rate limiter starts at whatever target it is first given (in both versions).
* Zero-length segments (two equal consecutive waypoints, or a vehicle that starts exactly on the first
  waypoint) divide by zero in the along-track calculation. Both versions then behave the same, by IEEE
  rules: the comparisons involving the resulting `NaN` are false, so a vehicle already inside the accept
  radius still moves on to the next segment. If it is not inside that radius, the reference heading and
  depth become `NaN`. That is a limitation of both implementations, not something the C++ port adds.
  Waypoint lists should not contain duplicates.

## How the port is checked

Guidance has memory (current segment, previous depth reference, previous timestamp), so single steps
are not enough. The parity tests replay whole sequences: the logged measurements of two Python
missions, and 60 synthetic missions with random waypoints, jumps past a waypoint, repeated timestamps
and timestamp gaps (`tools/make_parity_traces.py`). The references must agree to 1e-9 and `done` must
agree on every step. A Python test (`test_guidance_can_be_replayed_from_the_log_alone`) checks that
the logged measurements really do determine the references, which is what the C++ test depends on.
Mutation checks: removing the passed-segment rule, the `dt` clamp, changing the approach slowdown or
rate-limiting of the final depth each make tests fail.
