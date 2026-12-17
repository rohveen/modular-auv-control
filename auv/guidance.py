"""Line-of-sight waypoint guidance: Measurement -> (Reference, done)."""
import numpy as np

from .interfaces import Measurement, Reference


class LOSGuidance:
    def __init__(self, waypoints, cruise=0.5, lookahead=2.0, accept=1.0, finish_radius=0.5,
                 max_depth_rate=0.5):
        self.waypoints = [np.array(w, float) for w in waypoints]
        self.cruise, self.lookahead = cruise, lookahead
        self.accept, self.finish_radius = accept, finish_radius
        self.max_depth_rate = max_depth_rate   # m/s, max depth reference change rate
        self.path = None       # (N+1, 3) once started: start point + waypoints
        self.i = 0             # current segment index
        self.last_heading = 0.0
        self.last_z_d = None   # tracks previous depth reference for rate limiting
        self.last_t = None     # time of the previous update, to get the real step size

    def _segment(self, pos):
        p0, p1 = self.path[self.i], self.path[self.i + 1]
        seg = p1[:2] - p0[:2]
        L = np.linalg.norm(seg)
        d = pos[:2] - p0[:2]
        along = d @ seg / L
        dist = np.linalg.norm(p1[:2] - pos[:2])
        return p0, p1, seg, L, d, along, dist

    def _limited_depth(self, z_target, dt):
        """Move the depth reference toward z_target by at most max_depth_rate * dt."""
        if self.last_z_d is None:
            self.last_z_d = z_target
        max_step = self.max_depth_rate * dt
        self.last_z_d += float(np.clip(z_target - self.last_z_d, -max_step, max_step))
        return self.last_z_d

    def update(self, meas: Measurement):
        # step size comes from the measurement timestamps, so the depth rate limit holds for
        # any loop rate (a real vehicle's loop is neither exactly periodic nor 50 Hz)
        dt = 0.0 if self.last_t is None else max(0.0, meas.t - self.last_t)
        self.last_t = meas.t
        pos = meas.eta[:3]
        if self.path is None:
            self.path = np.vstack([pos, *self.waypoints])
            self.last_heading = meas.eta[5]
        n_seg = len(self.path) - 1

        while True:
            p0, p1, seg, L, d, along, dist = self._segment(pos)
            last = self.i == n_seg - 1
            if last:
                if dist < self.finish_radius or along > L:
                    return Reference(depth=self._limited_depth(p1[2], dt), heading=self.last_heading), True
                break
            if dist < self.accept or along > L:
                self.i += 1
                continue
            break

        alpha = np.arctan2(seg[1], seg[0])
        cross = -d[0] * np.sin(alpha) + d[1] * np.cos(alpha)
        psi_d = alpha + np.arctan2(-cross, self.lookahead)
        self.last_heading = psi_d

        err = (psi_d - meas.eta[5] + np.pi) % (2 * np.pi) - np.pi
        speed = self.cruise * max(0.0, np.cos(err))
        if last:
            speed = min(speed, 0.5 * dist + 0.05)

        z_d = self._limited_depth(p0[2] + (p1[2] - p0[2]) * np.clip(along / L, 0.0, 1.0), dt)

        return Reference(depth=z_d, heading=psi_d, surge=speed, sway=0.0), False