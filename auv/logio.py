"""Read and write the run log in the shared on-disk format (see docs/log_format.md).

One row per control step. The same columns are written by the Python simulator, are meant to be
written by the C++ control core and a hardware run, and are what parity tests replay. The in-memory
form is the dict returned by auv.sim.run().
"""
from pathlib import Path

import numpy as np

from .thrusters import NAMES

FORMAT = "auv-log"
VERSION = 1

EULER = ["x", "y", "z", "roll", "pitch", "yaw"]        # eta: position [m] and angles [rad], world NED
VEL = ["u", "v", "w", "p", "q", "r"]                   # nu: body velocities [m/s] and rates [rad/s]
WRENCH = ["X", "Y", "Z", "K", "M", "N"]                # tau: force [N] and moment [N m], body frame

# (column-name prefix, in-memory key, names of the sub-columns); None as a name list = scalar column
_GROUPS = [
    ("t", "t", None),
    ("dt", "dt", None),
    ("meas", "meas_eta", EULER),
    ("meas", "meas_nu", VEL),
    ("ref_depth", "ref_depth", None),
    ("ref_heading", "ref_heading", None),
    ("ref_surge", "ref_surge", None),
    ("ref_sway", "ref_sway", None),
    ("tau", "tau", WRENCH),
    ("u_cmd", "u_cmd", NAMES),
    ("u_act", "u_act", NAMES),
    ("true", "eta", EULER),
    ("true", "nu", VEL),
    ("depth_raw", "depth_raw", None),
]


def columns():
    """Column names in file order."""
    out = []
    for prefix, _, names in _GROUPS:
        out += [prefix] if names is None else [f"{prefix}_{n}" for n in names]
    return out


def write_log(path, log):
    """Write a run() log to `path`. Values are written with 17 significant digits (exact round trip)."""
    n = len(log["t"])
    cols = []
    for _, key, names in _GROUPS:
        a = np.asarray(log[key], float)
        cols.append(a.reshape(n, 1) if names is None else a.reshape(n, len(names)))
    data = np.hstack(cols)
    header = [f"# {FORMAT} v{VERSION}",
              "# time s; angles rad; velocities m/s; rates rad/s; forces N; moments N m; depth m (positive down); NED world frame; body-frame velocities and tau",
              ",".join(columns())]
    with open(Path(path), "w", newline="\n") as f:
        f.write("\n".join(header) + "\n")
        for row in data:
            f.write(",".join(f"{v:.17g}" for v in row) + "\n")


def read_log(path):
    """Read a log written by write_log(); returns the same dict layout as auv.sim.run()."""
    with open(Path(path)) as f:
        lines = f.read().splitlines()
    if not lines or lines[0].strip() != f"# {FORMAT} v{VERSION}":
        raise ValueError(f"{path}: not an {FORMAT} v{VERSION} file (first line: {lines[0] if lines else 'empty'!r})")
    body = [ln for ln in lines if not ln.startswith("#")]
    header, rows = body[0].split(","), body[1:]
    if header != columns():
        raise ValueError(f"{path}: columns do not match the {FORMAT} v{VERSION} schema")
    data = np.array([[float(v) for v in r.split(",")] for r in rows]).reshape(len(rows), len(header))
    out, i = {}, 0
    for _, key, names in _GROUPS:
        width = 1 if names is None else len(names)
        out[key] = data[:, i] if names is None else data[:, i:i + width]
        i += width
    return out
