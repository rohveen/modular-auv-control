"""Depth estimation from a pressure sensor.

Knows nothing about the simulator or the controller.
"""
import numpy as np


class DepthKalmanFilter:
    """Two-state Kalman filter: state [depth, depth rate], depth-only measurement.

    Process model: constant velocity with white acceleration noise (the vehicle's depth
    rate is allowed to drift, so the filter tracks ramps without lag, which a
    depth-only "depth doesn't change" model cannot do).

    Parameters
    ----------
    q : float
        Spectral density of the unmodelled vertical acceleration [m^2/s^3]. Larger tracks
        manoeuvres faster but passes more sensor noise. 0.03 was the minimum of a
        sweep over 0.001-3 on the simulator's step scenario (the optimum is flat: 0.01-0.1
        are all within about 8 %).
    r : float
        Depth sensor noise variance [m^2]. Use the sensor's real noise: the simulator's
        depth sigma is 0.01 m, so r = 1e-4. Too large an r makes the filter lag badly.
    rate_std0 : float
        Initial uncertainty (std dev) of the depth rate [m/s].
    """

    def __init__(self, q: float = 0.03, r: float = 1e-4, rate_std0: float = 1.0):
        self.q = q
        self.r = r
        self.rate_std0 = rate_std0
        self.reset()

    def reset(self):
        self.x = None   # [depth, rate]; None until the first measurement
        self.P = None

    @property
    def depth(self) -> float:
        return float(self.x[0])

    @property
    def rate(self) -> float:
        return float(self.x[1])

    def update(self, measurement: float, dt: float) -> float:
        """One predict-update cycle; returns the filtered depth [m]."""
        if self.x is None:  # start from the first sample, not from an assumed depth
            self.x = np.array([measurement, 0.0])
            self.P = np.diag([self.r, self.rate_std0 ** 2])
            return self.depth

        F = np.array([[1.0, dt], [0.0, 1.0]])
        Q = self.q * np.array([[dt ** 3 / 3.0, dt ** 2 / 2.0],
                               [dt ** 2 / 2.0, dt]])
        x = F @ self.x
        P = F @ self.P @ F.T + Q

        s = P[0, 0] + self.r                 # innovation variance
        k = P[:, 0] / s                      # Kalman gain (2,)
        self.x = x + k * (measurement - x[0])
        self.P = P - np.outer(k, P[0, :])
        return self.depth
