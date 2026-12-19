# Run log format (`auv-log v1`)

One file format for a run, written by the Python simulator today and meant to be written by the C++ control core and by a hardware run, so logs can be compared and replayed. Code: `auv/logio.py` (`write_log`, `read_log`). In memory the same data is the dict returned by `auv.sim.run()`.

## File layout

- CSV, UTF-8, `\n` line endings, one row per control step.
- Line 1 is exactly `# auv-log v1`. Line 2 is a comment listing the units. Line 3 is the column header. Everything after is data.
- Numbers are written with 17 significant digits, so a file reads back bit for bit.
- A reader must reject a file whose first line or column list differs from the version it supports.

## Conventions

| Quantity | Unit and frame |
|---|---|
| time `t`, step `dt` | s |
| position `x`, `y`, `z` | m, world NED frame; `z` is depth, positive down |
| angles `roll`, `pitch`, `yaw` | rad, ZYX Euler, world NED |
| velocities `u`, `v`, `w` | m/s, body frame |
| rates `p`, `q`, `r` | rad/s, body frame |
| force `X`, `Y`, `Z` / moment `K`, `M`, `N` | N / N m, body frame, about the centre of gravity |
| thruster commands | N, one column per thruster, order `H_FR, H_FL, H_RR, H_RL, V_FR, V_FL, V_RR, V_RL` |

## Columns (53)

| Columns | Meaning | In memory (`run()` key) |
|---|---|---|
| `t` | time of this control step | `t` |
| `dt` | time step used by this controller update | `dt` |
| `meas_x … meas_yaw` | **controller input**: the position and angles the controller was given. `meas_z` is the filtered depth when a depth filter is used | `meas_eta` |
| `meas_u … meas_r` | **controller input**: the body velocities and rates the controller was given | `meas_nu` |
| `ref_depth`, `ref_heading`, `ref_surge`, `ref_sway` | **controller input**: the reference (m, rad, m/s, m/s) | `ref_*` |
| `tau_X … tau_N` | **controller output**: commanded force and moment | `tau` |
| `u_cmd_<thruster>` | **allocator output**: commanded thrust per thruster | `u_cmd` |
| `u_act_<thruster>` | thrust actually produced (after thruster lag); simulator only; a hardware run without thrust feedback writes the commanded value | `u_act` |
| `true_x … true_yaw`, `true_u … true_r` | simulator ground truth; not available on hardware | `eta`, `nu` |
| `depth_raw` | the raw depth measurement before any filter | `depth_raw` |

The columns marked as controller input and output are exactly what a controller needs to be replayed: start a fresh controller, feed each row's inputs with that row's `dt`, and the outputs must match the logged `tau` and `u_cmd`. `tests/test_core.py::test_a_controller_can_be_replayed_from_the_log_alone` does this for the Python controller (to 1e-12); the C++ core is tested the same way against Python-written logs.

## Changing the format

Any change to columns, order, units or frames bumps the version number (`VERSION` in `auv/logio.py`, and the first line). Old files are then rejected instead of silently misread.
