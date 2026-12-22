"""Boat (tag plate) state in the world from tag detections: constant-velocity Kalman filter.

State [x, y, yaw, vx, vy, yaw_rate] (world ENU, rad), measurement [x, y, yaw] of the plate. Discrete white-noise
acceleration model (accel_std, yaw_accel_std). Measurements carry their own time (camera frame time): the filter is
predicted to that time and updated; peek(t) predicts further (now) without changing the state, so the image
processing delay is compensated. Measurements older than the filter time are dropped. Outliers (innovation
Mahalanobis distance > gate) are not used. z (plate height) is only kept as the last measurement (z is not followed).
"""
import math

import numpy as np

from .camera import wrap


class TagFilter:
    def __init__(self, cfg):
        self.qa = float(cfg['accel_std']) ** 2
        self.qr = float(cfg['yaw_accel_std']) ** 2
        self.R = np.diag([float(cfg['pos_std']) ** 2, float(cfg['pos_std']) ** 2,
                          math.radians(float(cfg['yaw_std_deg'])) ** 2])
        self.gate = float(cfg['gate'])
        self.reset()

    def reset(self):
        self.t = None
        self.x = np.zeros(6)
        self.P = np.eye(6)
        self.z_height = None
        self.n_updates = 0
        self.n_outliers = 0

    @property
    def ready(self):
        return self.t is not None

    def _FQ(self, dt):
        F = np.eye(6)
        F[0, 3] = F[1, 4] = F[2, 5] = dt
        Q = np.zeros((6, 6))
        for i, q in ((0, self.qa), (1, self.qa), (2, self.qr)):
            Q[i, i] = q * dt ** 4 / 4.0
            Q[i, i + 3] = Q[i + 3, i] = q * dt ** 3 / 2.0
            Q[i + 3, i + 3] = q * dt ** 2
        return F, Q

    def _predicted(self, t):
        dt = max(0.0, t - self.t)
        F, Q = self._FQ(dt)
        x = F @ self.x
        x[2] = wrap(x[2])
        return x, F @ self.P @ F.T + Q

    def init(self, t, z, z_height=None):
        """Start at measurement z = [x, y, yaw]: velocity 0 with a large uncertainty (1 m/s, 0.5 rad/s)."""
        self.t = float(t)
        self.x = np.array([z[0], z[1], wrap(z[2]), 0.0, 0.0, 0.0])
        self.P = np.diag([self.R[0, 0], self.R[1, 1], self.R[2, 2], 1.0, 1.0, 0.25])
        self.z_height = z_height
        self.n_updates = 1

    def update(self, t, z, z_height=None):
        """Measurement z = [x, y, yaw] at time t. Returns 'init', 'ok', 'old' (before the filter time) or 'outlier'."""
        if self.t is None:
            self.init(t, z, z_height)
            return 'init'
        if t < self.t - 1e-9:
            return 'old'
        x, P = self._predicted(t)
        y = np.array([z[0] - x[0], z[1] - x[1], wrap(z[2] - x[2])])
        S = P[:3, :3] + self.R
        d = math.sqrt(float(y @ np.linalg.solve(S, y)))
        self.t, self.x, self.P = float(t), x, P
        if d > self.gate:
            self.n_outliers += 1
            return 'outlier'
        K = P[:, :3] @ np.linalg.inv(S)
        self.x = x + K @ y
        self.x[2] = wrap(self.x[2])
        self.P = (np.eye(6) - K @ np.eye(3, 6)) @ P          # H = [I3 0]
        self.P = 0.5 * (self.P + self.P.T)
        if z_height is not None:
            self.z_height = z_height
        self.n_updates += 1
        return 'ok'

    def peek(self, t):
        """State predicted to time t (not stored): [x, y, yaw, vx, vy, yaw_rate]."""
        return self._predicted(t)[0]
