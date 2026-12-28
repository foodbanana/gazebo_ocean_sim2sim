"""Reference position of the flying drone for the drone_pushed termination (deployable logic, numpy only).

Isaac (drone_grasp_rl terminations.drone_pushed): while the fingers close, contact force > 0.5 N with the drone more
than 0.08 m from its hover controller's reference ``reference_pos_w`` = the arm shoved the drone. There the drone stays
within 16 mm (mean) / 42 mm (p99) of the reference without contact, so 0.08 m means a push. A PX4 drone does not: it
lags 4-10 cm behind a setpoint moving at 0.1 m/s (follow sweep_y / sweep_x, measured without contact: mean 62 / 48 mm,
max 108 / 85 mm) and sits off it in wind. So the reference here is where the drone would be without the touch:

    model    PX4 response model driven by the setpoint (x, y: below, z: the setpoint), run from ``warm`` s before the
             episode, plus the drone's offset from it (drone - model) at its last step without contact (before the
             first contact: the drone itself). Error within 1 s after a touch without a push (free-flight records,
             held-out half): p99 27 mm sweep_y, 19 mm sweep_x, 16 mm hold
    contact  the setpoint plus the drone's offset from it at its last step without contact (no model; p99 113 / 119 /
             18 mm in the same test: only for a still setpoint)
    target   the setpoint itself (Isaac literal; the PX4 lag counts as a push)

Response model: per axis, 10 Hz, x[k] = a1 x[k-1] + a2 x[k-2] + b0 u[k] + b1 u[k-1] + b2 u[k-2] (DC gain 1),
u = the PX4 position setpoint (``target`` of /drone/px4/state; velocity feedforward included by the follow / hover
reference). Fitted by scripts/px4_track_fit.py on 40 s of free flight each in follow sweep_y and sweep_x (calm,
SPRY+, PX4 v1.16 SITL); refit after PX4 gain or airframe changes.
"""

import numpy as np

DT = 0.1
MODEL = {               # axis: (a1, a2, b0, b1, b2), world x / y
    'x': (1.7266, -0.7656, -0.0477, 0.1612, -0.0746),
    'y': (1.8423, -0.8649, -0.0668, 0.2088, -0.1193),
}
MODES = ('model', 'contact', 'target')


class PushReference:
    """One episode. ``setpoint(t, extrapolate)`` gives the PX4 setpoint (3,) at sim time t (None if not known yet;
    extrapolate: a little past the last sample); ``update`` per policy step returns the three references (world (3,))
    and keeps the one of ``mode`` in ``self.ref``."""

    def __init__(self, mode, setpoint, t0, t_first=None, model=MODEL, warm=5.0):
        if mode not in MODES:
            raise ValueError(f'push_reference must be one of {MODES}: {mode}')
        self.mode, self.setpoint = mode, setpoint
        self.coef = [np.asarray(model['x'], float), np.asarray(model['y'], float)]
        start = t0 - warm if t_first is None else max(t0 - warm, t_first)
        self.g0 = start                      # model grid: g0 + k DT
        self.u, self.m = [], []               # setpoints, model output on the grid (xy)
        self.touched = False
        self.off = {'model': np.zeros(3), 'contact': np.zeros(3)}
        self.ref = None

    def _extend(self, t):
        """Model on the grid up to time t (as far as setpoints are known)."""
        while self.g0 + len(self.u) * DT <= t + 1e-9:
            u = self.setpoint(self.g0 + len(self.u) * DT, False)
            if u is None:
                break
            u = np.asarray(u, float)
            if len(self.u) < 2:
                m = u[:2].copy()                # starts at rest on the setpoint
            else:
                m = np.array([c[0] * self.m[-1][i] + c[1] * self.m[-2][i] + c[2] * u[i] + c[3] * self.u[-1][i]
                              + c[4] * self.u[-2][i] for i, c in enumerate(self.coef)])
            self.u.append(u)
            self.m.append(m)

    def _model_at(self, t, target):
        self._extend(t)
        if not self.m:
            return target.copy()
        k = (t - self.g0) / DT
        i = min(int(np.floor(k)), len(self.m) - 1)
        m = self.m[i]
        if i >= 1:                               # linear between grid points (extrapolated by at most 0.1 s)
            m = m + (self.m[i] - self.m[i - 1]) * min(k - i, 1.0)
        return np.array([m[0], m[1], target[2]])

    def update(self, t, drone_pos, contact):
        """drone_pos (3,) world, contact: force above the term's threshold at this step."""
        target = self.setpoint(t, True)
        if target is None:
            return None
        target = np.asarray(target, float)
        model = self._model_at(t, target)
        if not contact and not self.touched:
            self.off = {'model': drone_pos - model, 'contact': drone_pos - target}
        self.touched = self.touched or contact
        refs = {'target': target, 'contact': target + self.off['contact'], 'model': model + self.off['model']}
        self.ref = refs[self.mode]
        return refs
