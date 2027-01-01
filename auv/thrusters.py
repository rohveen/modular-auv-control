"""Thruster geometry and allocation (generalized force/torque -> per-thruster thrust).

BlueROV2-Heavy-style layout: 4 vectored horizontal thrusters (surge, sway, yaw) and
4 vertical thrusters (heave, roll, pitch). Gives full 6-DOF control authority.
"""
from dataclasses import dataclass, field

import numpy as np

NAMES = ["H_FR", "H_FL", "H_RR", "H_RL", "V_FR", "V_FL", "V_RR", "V_RL"]


def _column(pos, direction):
    pos = np.asarray(pos, float)
    d = np.asarray(direction, float)
    d = d / np.linalg.norm(d)
    return np.concatenate([d, np.cross(pos, d)])  # [force; moment about CG]


def default_B():
    cols = [
        _column((0.14, 0.10, 0.0), (1, -1, 0)),   # H_FR
        _column((0.14, -0.10, 0.0), (1, 1, 0)),   # H_FL
        _column((-0.14, 0.10, 0.0), (1, 1, 0)),   # H_RR
        _column((-0.14, -0.10, 0.0), (1, -1, 0)), # H_RL
        _column((0.12, 0.22, 0.0), (0, 0, 1)),    # V_FR
        _column((0.12, -0.22, 0.0), (0, 0, 1)),   # V_FL
        _column((-0.12, 0.22, 0.0), (0, 0, 1)),   # V_RR
        _column((-0.12, -0.22, 0.0), (0, 0, 1)),  # V_RL
    ]
    return np.array(cols).T  # 6 x 8


def check_effectiveness(effectiveness, n):
    e = np.asarray(effectiveness, float)
    if e.shape != (n,) or not np.all(np.isfinite(e)) or np.any((e != 0.0) & ((e < 0.05) | (e > 2.0))):
        raise ValueError(f"effectiveness must be {n} values, each 0 or in [0.05, 2]")
    return e


@dataclass
class ThrusterConfig:
    max_thrust: float = 40.0   # N per thruster (each direction)
    time_constant: float = 0.15  # s, first-order thruster lag (an ASSUMPTION, not a datasheet value)
    B: np.ndarray = field(default_factory=default_B)
    # --- plant-side thruster imperfections (used by the simulated vehicle only; the controller and
    # allocator do not know about them). All default to "ideal", which leaves a run unchanged. ---
    dead_zone: float = 0.0   # N: commands with |u| <= dead_zone produce no thrust (ESC dead band)
    breakout: float = 0.0    # N: thrust just outside the dead zone (the jump when the motor starts)
    max_forward: float | None = None  # N: most thrust the thruster can deliver forward (None: max_thrust)
    max_reverse: float | None = None  # N: most thrust it can deliver in reverse (None: max_thrust)

    def __post_init__(self):
        self.B_pinv = np.linalg.pinv(self.B)
        if not (np.isfinite(self.dead_zone) and 0.0 <= self.dead_zone < self.max_thrust):
            raise ValueError("dead_zone must be finite and in [0, max_thrust)")
        if not (np.isfinite(self.breakout) and 0.0 <= self.breakout < self.max_thrust):
            raise ValueError("breakout must be finite and in [0, max_thrust)")
        for name in ("max_forward", "max_reverse"):
            v = getattr(self, name)
            if v is not None and not (np.isfinite(v) and v > 0.0):
                raise ValueError(f"{name} must be a positive finite number or None")

    @property
    def forward_limit(self):
        return self.max_thrust if self.max_forward is None else self.max_forward

    @property
    def reverse_limit(self):
        return self.max_thrust if self.max_reverse is None else self.max_reverse

    def plant_thrust(self, u_cmd):
        """What the thrusters are driven toward for a commanded thrust u_cmd [N] (before the lag).

        The command is clipped to +-max_thrust (full scale, what the controller thinks it has), passed
        through the dead zone and breakout step, and then clipped to what the thruster can deliver in
        each direction. With the defaults this is just the clip to +-max_thrust.
        Between the dead zone and full scale the curve is a straight line from `breakout` to
        full scale, so full-scale commands still give full-scale thrust.
        """
        u = np.clip(np.asarray(u_cmd, float), -self.max_thrust, self.max_thrust)
        if self.dead_zone > 0.0 or self.breakout > 0.0:
            a = np.abs(u)
            slope = (self.max_thrust - self.breakout) / (self.max_thrust - self.dead_zone)
            shaped = np.where(a <= self.dead_zone, 0.0, self.breakout + (a - self.dead_zone) * slope)
            u = np.sign(u) * shaped
        return np.clip(u, -self.reverse_limit, self.forward_limit)

    @property
    def n(self):
        return self.B.shape[1]

    def allocate(self, tau_cmd, effectiveness=None):
        """Minimum-norm allocation. If any thruster saturates, scale all thrusters
        down together so the direction of the commanded force/torque is preserved.

        effectiveness (optional, one value per thruster): how much thrust each thruster really delivers per newton commanded,
        0 for a dead one. The allocation then uses B*diag(effectiveness), so a failed thruster gets no command and the others
        take its share. Each value must be 0 or in [0.05, 2]: below 5 % treat the thruster as failed. None (the default)
        means all healthy and takes exactly the original path.
        """
        if effectiveness is None:
            u = self.B_pinv @ np.asarray(tau_cmd, float)
        else:
            e = check_effectiveness(effectiveness, self.n)
            u = np.linalg.pinv(self.B * e[None, :]) @ np.asarray(tau_cmd, float)
            u[e == 0.0] = 0.0  # a failed thruster gets exactly no command (the pseudo-inverse leaves rounding dust)
        peak = np.max(np.abs(u))
        if peak > self.max_thrust:
            u = u * (self.max_thrust / peak)
        return u
