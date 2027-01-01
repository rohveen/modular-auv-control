"""Water-relative velocity and current estimation from a model-based extended Kalman filter.

The vehicle measures its velocity over the ground (nu). The Munk moment, drag and the added-mass coupling all depend on its
velocity relative to the water, nu_r = nu - R^T v_c, and the controller has no direct measurement of the current v_c.
This filter gets it from the dynamics: the thrust it commanded predicts how fast the vehicle moves through the water; the
difference between that and the measured ground velocity is the current.

    state   x = [v_r (body-frame linear velocity relative to water, 3), v_c (current in the world frame, 3)]
    process  v_r_dot = M^-1 (tau - C(v_r, w) - D(v_r) - g(eta))   (translational part of the plant model; w measured)
             v_c_dot = 0 + white noise (random walk)
    measure  z = v_r + R^T v_c   (the measured body velocity)

It uses a NOMINAL model: parameters, thruster allocation matrix and an assumed first-order thruster lag. It does not know about
thrust-gain errors, a dead zone, or wrong drag or added-mass values; those turn into current-estimate error (docs/current_estimator.md).
Knows nothing about the simulator or the controller.
"""
import numpy as np

from .frames import rot_zyx
from .thrusters import ThrusterConfig
from .vehicle import VehicleParams, restoring


class RelativeVelocityEstimator:
    """Parameters
    ----------
    q_acc : float
        Std dev [m/s^2 per sqrt(s)] of the unmodelled acceleration of the vehicle through the water (model error).
        0.05 and q_cur = 0.05 came from a sweep on development seeds (100-101, not the study seeds) over a nominal plant and plants with
        thrust -20 %, drag +30 % and added mass +20 %: smaller q_acc is more accurate when the model is right and made no
        difference when thrust or drag is wrong (the error stays about 0.095 m/s, see docs/current_estimator.md).
    q_cur : float
        Std dev [m/s per sqrt(s)] of the horizontal current's random walk.
    q_cur_z : float or None
        Same for the vertical current; None uses q_cur. A small value is the prior that the current is horizontal (a vertical
        current is rare, and without the prior an unmodelled vertical force, such as a net-buoyancy error, is read as one).
    r : float
        Std dev [m/s] of the velocity measurement noise.
    """

    def __init__(self, params=None, thrusters=None, q_acc=0.05, q_cur=0.05, r=0.01, q_cur_z=None):
        if not all(np.isfinite(v) and v >= 0.0 for v in (q_acc, q_cur)) or not (np.isfinite(r) and r > 0.0) or \
                (q_cur_z is not None and not (np.isfinite(q_cur_z) and q_cur_z >= 0.0)):
            raise ValueError("q_acc, q_cur and q_cur_z must be finite and not negative, and r must be positive")
        self.p = params or VehicleParams()
        self.thr = thrusters or ThrusterConfig()
        self.M = self.p.mass_diag()
        self.lin = np.array(self.p.lin_damp)
        self.quad = np.array(self.p.quad_damp)
        self.q_acc, self.q_cur, self.r = q_acc, q_cur, r
        self.q_cur_z = q_cur if q_cur_z is None else q_cur_z
        self._p0_cur_z = 0.3 if q_cur_z is None else 0.01  # initial std dev of the vertical current [m/s]
        self.reset()

    def reset(self):
        self.x = None
        self.P = None
        self.thrust = np.zeros(self.thr.n)  # assumed (lagged) thruster output

    @property
    def v_rel(self):
        return self.x[:3].copy()

    @property
    def current(self):
        return self.x[3:].copy()

    def update(self, meas, u_last, dt):
        """meas: Measurement; u_last: thruster command sent on the previous step [N, shape (n,)] or None; returns v_rel (body, 3)."""
        z = np.asarray(meas.nu[:3], float)
        R = rot_zyx(*meas.eta[3:])
        if self.x is None:  # start by assuming no current
            self.x = np.concatenate([z, np.zeros(3)])
            self.P = np.diag([0.3 ** 2] * 3 + [0.3 ** 2] * 2 + [self._p0_cur_z ** 2])
            return self.v_rel
        # assumed thruster output: first-order lag toward the last command
        a = 1.0 - np.exp(-dt / self.thr.time_constant)
        u_last = np.zeros(self.thr.n) if u_last is None else np.asarray(u_last, float)
        self.thrust = self.thrust + a * (np.clip(u_last, -self.thr.max_thrust, self.thr.max_thrust) - self.thrust)
        force = (self.thr.B @ self.thrust)[:3]

        v = self.x[:3]
        w = np.asarray(meas.nu[3:], float)
        Mt = self.M[:3]
        g = restoring(self.p, meas.eta)[:3]
        accel = (force - np.cross(w, Mt * v) - (self.lin[:3] + self.quad[:3] * np.abs(v)) * v - g) / Mt
        # Jacobian of the acceleration with respect to v_r
        wx = np.array([[0.0, -w[2], w[1]], [w[2], 0.0, -w[0]], [-w[1], w[0], 0.0]])
        J = (-wx * Mt[None, :] - np.diag(self.lin[:3] + 2.0 * self.quad[:3] * np.abs(v))) / Mt[:, None]
        F = np.eye(6)
        F[:3, :3] += dt * J
        x = self.x.copy()
        x[:3] = v + dt * accel
        Q = np.diag([self.q_acc ** 2 * dt] * 3 + [self.q_cur ** 2 * dt] * 2 + [self.q_cur_z ** 2 * dt])
        P = F @ self.P @ F.T + Q

        H = np.hstack([np.eye(3), R.T])
        S = H @ P @ H.T + np.eye(3) * self.r ** 2
        K = P @ H.T @ np.linalg.inv(S)
        self.x = x + K @ (z - (x[:3] + R.T @ x[3:]))
        I_KH = np.eye(6) - K @ H
        self.P = I_KH @ P @ I_KH.T + K @ (np.eye(3) * self.r ** 2) @ K.T  # Joseph form
        return self.v_rel
