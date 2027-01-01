"""Cascaded PID controller: Measurement + Reference -> generalized force/torque tau (6,).

Derivative terms use measured velocities instead of differentiating noisy positions.
Knows nothing about the simulator or the thrusters.
"""
from dataclasses import dataclass, field

import numpy as np

from .frames import euler_rate_matrix, rot_zyx, wrap
from .interfaces import Measurement, Reference


@dataclass
class Gains:
    # depth loop: kp [N/m], ki [N/(m s)], kd [N s/m]
    depth: tuple = (60.0, 8.0, 70.0)
    # heading loop: kp [N m/rad], ki [N m/(rad s)], kd [N m s/rad]
    heading: tuple = (4.0, 0.8, 3.0)
    # roll and pitch leveling: kp [N m/rad], kd [N m s/rad]; ki [N m/(rad s)] is the integral gain
    attitude: tuple = (4.0, 1.5)
    attitude_ki: float = 0.0
    # Munk-moment feedforward for roll and pitch: the added masses (surge, sway, heave) [kg] the controller assumes;
    # None (default) switches it off. munk_limit [N m] caps each feedforward torque (see docs/munk_feedforward.md).
    munk_added: tuple | None = None
    munk_limit: float = 1.5
    # body-frame surge speed loop: kp [N s/m], ki [N/m]
    surge: tuple = (40.0, 10.0)
    # body-frame sway speed loop: kp [N s/m], ki [N/m]
    sway: tuple = (40.0, 10.0)
    # integrator clamps: depth [N], heading and roll/pitch [N m], speed loops [N]
    i_limit: dict = field(default_factory=lambda: {"depth": 40.0, "heading": 1.5, "attitude": 4.0, "speed": 20.0})
    # integrate only when |error| is inside this zone: depth [m], heading and roll/pitch [rad]
    i_zone: dict = field(default_factory=lambda: {"depth": 0.3, "heading": np.radians(20.0),
                                                  "attitude": np.radians(20.0)})
    # heading reference rate limit [rad/s]; None disables the filter
    heading_rate: float = np.radians(50.0)


class HeadingRefFilter:
    """Rate limiter on the heading reference: moves psi_f toward the target at max_rate (rad/s).

    Keeps the heading error seen by the PID small throughout the manoeuvre,
    which prevents the integrator from winding up and the derivative term from
    kicking hard at the start of a large step.

    The filter state starts from the *measured* heading on the first update after
    reset(), so a vehicle that is already pointing where it is told to point
    sees no reference motion at all.
    """

    def __init__(self, max_rate: float):
        self.max_rate = max_rate   # rad/s
        self.psi_f = None          # filtered heading reference; None until first update

    def reset(self):
        self.psi_f = None

    def update(self, psi_target: float, psi_meas: float, dt: float) -> float:
        if self.psi_f is None:
            self.psi_f = wrap(psi_meas)
        # work in the shortest angular direction
        err = wrap(psi_target - self.psi_f)
        max_step = self.max_rate * dt
        self.psi_f = wrap(self.psi_f + np.clip(err, -max_step, max_step))
        return self.psi_f


class VehicleController:
    def __init__(self, gains=None):
        self.g = gains or Gains()
        if not (np.isfinite(self.g.munk_limit) and self.g.munk_limit >= 0.0):
            raise ValueError("munk_limit must be finite and not negative")
        if self.g.munk_added is not None and (len(self.g.munk_added) != 3 or
                                              not np.all(np.isfinite(self.g.munk_added))):
            raise ValueError("munk_added must be three finite added masses (surge, sway, heave)")
        self.heading_filter = (
            HeadingRefFilter(self.g.heading_rate)
            if self.g.heading_rate is not None
            else None
        )
        self.reset()

    def reset(self):
        self.i_depth = self.i_head = self.i_surge = self.i_sway = 0.0
        self.i_roll = self.i_pitch = 0.0
        if self.heading_filter is not None:
            self.heading_filter.reset()

    @staticmethod
    def _clamp(x, lim):
        return float(np.clip(x, -lim, lim))

    def update(self, meas: Measurement, ref: Reference, dt: float) -> np.ndarray:
        g, lim = self.g, self.g.i_limit
        phi, theta, psi = meas.eta[3:]
        R = rot_zyx(phi, theta, psi)
        z_dot = (R @ meas.nu[:3])[2]
        psi_dot = (euler_rate_matrix(phi, theta) @ meas.nu[3:])[2]

        # depth (world z) -> force along world z
        e_z = ref.depth - meas.eta[2]
        if abs(e_z) < g.i_zone["depth"]:  # conditional integration: no windup on big steps
            self.i_depth = self._clamp(self.i_depth + g.depth[1] * e_z * dt, lim["depth"])
        f_z = g.depth[0] * e_z + self.i_depth - g.depth[2] * z_dot

        # heading -> yaw moment  (filtered reference reduces overshoot on large steps)
        psi_d = (
            self.heading_filter.update(ref.heading, psi, dt)
            if self.heading_filter is not None
            else ref.heading
        )
        e_psi = wrap(psi_d - psi)
        if abs(e_psi) < g.i_zone["heading"]:
            self.i_head = self._clamp(self.i_head + g.heading[1] * e_psi * dt, lim["heading"])
        n = g.heading[0] * e_psi + self.i_head - g.heading[2] * psi_dot

        # roll / pitch leveling (PID; with attitude_ki = 0 this is the PD loop). Conditional integration,
        # like depth and heading: no windup while the vehicle is far from level, and a clamp.
        if abs(phi) < g.i_zone["attitude"]:
            self.i_roll = self._clamp(self.i_roll - g.attitude_ki * phi * dt, lim["attitude"])
        if abs(theta) < g.i_zone["attitude"]:
            self.i_pitch = self._clamp(self.i_pitch - g.attitude_ki * theta * dt, lim["attitude"])
        k = -g.attitude[0] * phi + self.i_roll - g.attitude[1] * meas.nu[3]
        m = -g.attitude[0] * theta + self.i_pitch - g.attitude[1] * meas.nu[4]
        if g.munk_added is not None:
            # Munk moment on the body: (v x M v), with v the measured body velocity. Cancel it:
            # roll  v*w*(Za - Ya), pitch  u*w*(Xa - Za). The rigid-body mass cancels in the differences.
            # velocity relative to the water if an estimator supplies it, otherwise over the ground
            u, v, w = (meas.v_rel if meas.v_rel is not None else meas.nu[:3])
            xa, ya, za = g.munk_added
            k = k + self._clamp(v * w * (za - ya), g.munk_limit)
            m = m + self._clamp(u * w * (xa - za), g.munk_limit)

        # body-frame speed loops (PI)
        e_u = ref.surge - meas.nu[0]
        e_v = ref.sway - meas.nu[1]
        self.i_surge = self._clamp(self.i_surge + g.surge[1] * e_u * dt, lim["speed"])
        self.i_sway = self._clamp(self.i_sway + g.sway[1] * e_v * dt, lim["speed"])
        f_x = g.surge[0] * e_u + self.i_surge
        f_y = g.sway[0] * e_v + self.i_sway

        force = np.array([f_x, f_y, 0.0]) + R.T @ np.array([0.0, 0.0, f_z])
        return np.concatenate([force, [k, m, n]])