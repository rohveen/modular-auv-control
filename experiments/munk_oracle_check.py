"""Diagnostic for experiments/munk_study.py: why does the Munk feedforward help the mission but hurt the step?

The plant's Munk moment uses the vehicle's velocity relative to the WATER; the controller only has velocity over the ground.
Here the same feedforward is run twice, once with the ground velocity (all the controller really has) and once with an
ORACLE water-relative velocity (ground velocity minus the current in the body frame), noise off, seed 1. Not a controller option.

    python experiments/munk_oracle_check.py
"""
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

import numpy as np

import auv.scenarios as sc
from auv.controller import Gains
from auv.frames import rot_zyx
from auv.interfaces import Measurement
from auv.vehicle import SimulatedVehicle, VehicleParams

ORIGINAL = SimulatedVehicle.read_state


def oracle_state(self):
    m = ORIGINAL(self)
    vc, _ = self.current(self.t)
    nu = m.nu.copy()
    nu[:3] -= rot_zyx(*self.x[3:6]).T @ vc
    return Measurement(t=m.t, eta=m.eta, nu=nu)


def peaks(gains):
    s, _ = sc.run_step(seed=1, gains=gains, noise=False)
    m, _, _, _ = sc.run_mission(sc.CURRENT, sc.GUST, seed=1, gains=gains, noise=False)
    tilt = lambda log: float(np.degrees(np.abs(log["eta"][:, 3:5]).max()))
    return tilt(s), tilt(m)


if __name__ == "__main__":
    ff = Gains(munk_added=VehicleParams().added[:3])
    for label, gains, state in (("no feedforward", Gains(), ORIGINAL), ("feedforward, ground velocity", ff, ORIGINAL),
                                ("feedforward, ORACLE water-relative velocity", ff, oracle_state)):
        SimulatedVehicle.read_state = state
        step, mission = peaks(gains)
        print(f"{label:46s} step peak {step:5.1f} deg, mission peak {mission:5.1f} deg")
    SimulatedVehicle.read_state = ORIGINAL
