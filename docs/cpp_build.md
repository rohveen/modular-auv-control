# Building and testing the C++ core

The C++ code (`cpp/`) is the controller core that will run on the vehicle. Python keeps the
dynamics, scenarios and plots. The two are tied together by **parity tests**: the Python simulator
writes logs (`docs/log_format.md`), and the C++ code replays the same inputs and must reproduce
Python's outputs.

What exists so far: the thruster allocator (`cpp/src/allocator.cpp`), a reader for the log format
(`cpp/src/log.cpp`), the frame maths (`cpp/src/frames.cpp`) and the cascaded PID controller with
the heading reference filter (`cpp/src/controller.cpp`, `cpp/src/heading_filter.cpp`, see
`docs/cpp_controller.md`) and the line-of-sight guidance (`cpp/src/guidance.cpp`, see
`docs/cpp_guidance.md`). The simulator stays in Python; a pybind11 module that lets Python run the
C++ controller is the next step.

## What the tests check

| Test | What it proves |
|---|---|
| `Allocator.*` | Geometry, zero input, pure heave, exact reproduction of a feasible request, saturation scales all thrusters by one common factor |
| `LogFormat.*` | C++ column offsets match the Python column names; foreign or wrong-version files are rejected |
| `Frames.*` | `wrap`, `rot_zyx`, `euler_rate_matrix` on known values (wrap interval, yaw 90 deg points east, orthonormality) |
| `Controller.*` | Zero error gives zero force; depth force is kp*e + ki*e*dt; integrators clamp at their limits; no windup outside the integration zone; reset; shortest-way heading error; leveling signs |
| `HeadingFilter.*` | Starts from the measured heading, ramps at the rate limit, stops at the target, shortest way across the +/-180 deg seam, reset, zero dt |
| `ControllerParity.*WithHeadingFilter`, `*WithoutFilter` | Replays the logged measurements, references and dt of two Python runs, with the heading filter on and off, and reproduces the logged force/torque to 1e-9 (measured difference: about 1e-14) |
| `ControllerParity.RandomSingleSteps*` | 1000 random states (roll/pitch to 0.8 rad, yaw up to 7 rad, depth errors both sides of the integration zone) against Python, filter on and off |
| `Guidance.*` | Straight leg, depth rate limit with the real timestep (and dt clamped at 0), lookahead steering, waypoint switching, passed segments, finish and hold, approach slowdown, mission started at its end |
| `GuidanceParity.Mission*` | Replays the logged measurements of two Python missions (with current, in still water) and reproduces every logged reference to 1e-9; `done` only on the last row |
| `GuidanceParity.RandomMissions*` | 80 synthetic missions (random waypoints, jumps past a waypoint, repeated and gapped timestamps; 20 of them with a leg that only changes depth), over 5000 steps, against Python |
| `tests/test_cpp_backend.py` (pytest) | The Python wrappers (allocator incl. saturation, controller for three gain sets incl. reset, guidance path and `done`), and whole closed-loop step and mission runs with `backend="cpp"` against `backend="python"` on the same seed. Skipped when the module is not built |
| `AllocatorParity.StepScenario`, `.WaypointMission` | For every logged step of the two standard runs, C++ `allocate(tau)` equals Python's logged thrust commands to 1e-9 N |
| `AllocatorParity.RandomRequestsIncludingSaturated` | Same comparison on 2000 random requests, over 300 of them beyond the 40 N limit (the standard scenarios never saturate, so this is the only test of that branch against Python) |

The `make_parity_traces` test runs first and asks Python to write the logs into `build/traces/`.

## Route 1: GitHub Actions (nothing to install)

Push a branch or open a pull request. The `cpp` job in `.github/workflows/tests.yml` builds in
Release, runs all tests, then rebuilds and reruns with AddressSanitizer and UBSan. Results appear
under the repository's Actions tab.

## Route 2: GitHub Codespaces (cloud Linux, nothing local)

Open the repository in a Codespace, then in its terminal:

    sudo apt-get update && sudo apt-get install -y libeigen3-dev ninja-build
    cmake -S . -B build -G Ninja -DCMAKE_BUILD_TYPE=Release
    cmake --build build
    ctest --test-dir build --output-on-failure

## Route 3: local Linux, WSL2 or macOS

Same commands as Route 2 (macOS: `brew install eigen cmake ninja`). Needs a C++17 compiler,
CMake 3.16+ and Python 3 with `numpy` (`pip install -r requirements.txt`).

## Route 4: local Windows with MSVC

Install "Build Tools for Visual Studio" with the C++ workload and CMake, then from a
"Developer PowerShell":

    cmake -S . -B build -DEigen3_DIR=<folder containing Eigen3Config.cmake>
    cmake --build build --config Release
    ctest --test-dir build -C Release --output-on-failure

If Eigen is not installed, CMake downloads it from GitLab (needs network access to gitlab.com).
GoogleTest is found if installed, otherwise downloaded from GitHub.

## Building the Python module

The C++ core can also be driven from the Python simulator. This builds `auv/_auv_cpp` (pybind11) next to
the Python package:

    pip install pybind11
    cmake -S . -B build-py -G Ninja -DCMAKE_BUILD_TYPE=Release -DAUV_BUILD_PYTHON=ON \
          -Dpybind11_DIR=$(python -m pybind11 --cmakedir)
    cmake --build build-py

(Without `-Dpybind11_DIR`, CMake downloads pybind11. On Windows, run the same from a Developer
PowerShell without `-G Ninja`, and add `--config Release` to the build.) Then:

    python run_demo.py --backend cpp                  # the demo with the C++ controller and guidance
    python experiments/backend_comparison.py          # 20 seeds, both backends, compares everything
    python -m pytest -q                               # tests/test_cpp_backend.py now runs instead of skipping

`backend="cpp"` is also an argument of `run_step` and `run_mission` in `auv/scenarios.py`. The wrappers in
`auv/backends.py` have the same interface as the Python classes, so the simulator does not know which one
it is driving. The dynamics, sensors, estimator, scenarios and plots stay in Python in both cases.

**Result (20 seeds, step and both missions):** the logged trajectories differ by at most 4e-15 m in
position and 2e-13 in the commands, every metric agrees to better than 1e-14 relative (more than ten orders of magnitude below the
spread of that metric over seeds, so every difference is rounding), and mission times are identical. The C++ backend is not noticeably faster here
(about 20 s against 22 s for 20 missions), because the simulator, which stays in Python, takes almost all the time.
The point of the C++ core is that the same code can run on the vehicle, not speed in simulation.

## Tolerances

Parity is compared at 1e-9 N. Python and C++ may differ in the last digits (different libraries,
different platforms; the committed metrics already differ by up to 3e-15 relative between Windows
and Linux), so exact equality is deliberately not required. Once the controller is ported, the
closed loop is compared by metrics against the 20-seed spread, not by trajectory, because tiny
differences are amplified over a long run.
