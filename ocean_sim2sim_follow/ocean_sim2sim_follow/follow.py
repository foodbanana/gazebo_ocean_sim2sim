"""Follow target of the drone from the boat (tag) filter (config/tag_follow.yaml follow).

Modes (command from the scene, /drone/follow/cmd):
  off      no setpoints, filter reset (episode reset)
  observe  filter only (tag statistics), no setpoints
  hold     follow at the offset: target_xy = tag_xy + Rz(tag_yaw) offset_tag, yaw = tag_yaw + yaw_offset,
           z = world z (not followed; the arm absorbs the heave), velocity feedforward = boat velocity at the offset
           (v_tag + yaw_rate x R offset)
  sweep_y  hold + constant-speed back and forth along `axis` (tag frame) between -amplitude and +amplitude around the
           offset, starting at 0 towards + (config follow.sweep: tag y = left-right of the boat). Old name: sweep
  sweep_x  the same with config follow.sweep_x (tag x = front-back of the boat)
States: wait (until n_init detections; no setpoints, the bridge keeps the hover point) -> follow -> predict (tag lost
  <= predict_timeout: filter prediction) -> hold (lost longer: world hold at the last target, velocity 0) -> follow
  again at the next detection (filter restarted after reinit_after, n_init detections again). After wait / hold the
  target catches up with at most slew_speed on top of the feedforward (no jump).
"""
import math

import numpy as np

from .camera import wrap
from .tagfilter import TagFilter

MODES = ('off', 'observe', 'hold', 'sweep_y', 'sweep_x', 'sweep')     # sweep = sweep_y (old name)
SWEEPS = {'sweep_y': ('sweep', [0.0, 1.0], 0.15), 'sweep_x': ('sweep_x', [1.0, 0.0], 0.08)}
# sweep mode -> (config key under follow, default axis, default amplitude [m]); default speed 0.10 m/s
FOLLOWING = ('hold', 'sweep_y', 'sweep_x')


def triangle(s, amplitude):
    """Back and forth between -A and +A at unit speed along the path: position and direction (+1 / -1) after path
    length s, starting at 0 towards +."""
    if amplitude <= 0:
        return 0.0, 0.0
    period = 4.0 * amplitude
    u = (s + amplitude) % period                     # 0 .. 4A, u = A at s = 0
    if u < 2.0 * amplitude:
        return u - amplitude, 1.0
    return 3.0 * amplitude - u, -1.0


class Follower:
    def __init__(self, cfg_follow, cfg_filter):
        c = cfg_follow
        self.n_init = int(c['n_init'])
        self.predict_timeout = float(c['predict_timeout'])
        self.reinit_after = float(c['reinit_after'])
        self.slew_speed = float(c['slew_speed'])
        self.sweep_cfgs = {}
        for mode, (key, axis, amplitude) in SWEEPS.items():
            sw = c.get(key) or {}
            self.sweep_cfgs[mode] = {'axis': [float(v) for v in sw.get('axis', axis)],
                                     'amplitude': float(sw.get('amplitude', amplitude)),
                                     'speed': float(sw.get('speed', 0.10))}
        self.kf = TagFilter(cfg_filter)
        self.mode, self.state = 'off', 'off'
        self.offset = np.zeros(2)
        self.yaw_offset, self.z = 0.0, None
        self.sweep = dict(self.sweep_cfgs['sweep_y'])
        self.t_start = None
        self.t_det = None           # last accepted detection
        self.n_run = 0              # accepted detections since the filter (re)start
        self.cmd_p, self.cmd_yaw, self.t_cmd = None, None, None
        self.slewing = False
        self.counts = {'detections': 0, 'outliers': 0, 'old': 0, 'reinit': 0, 'holds': 0}

    # -- inputs --
    def command(self, cmd, t):
        """cmd: {"mode": off|observe|hold|sweep_y|sweep_x (sweep = sweep_y), "offset_tag": [dx, dy], "yaw_offset": rad,
        "z": world z,
        "sweep": {"axis", "amplitude", "speed"} (optional, defaults from the config), "p_start": [x, y, z] and
        "yaw_start": the drone target now (the catch-up starts there)}."""
        mode = cmd.get('mode')
        if mode not in MODES:
            raise ValueError(f'mode must be one of {MODES}: {mode}')
        if mode == 'sweep':
            mode = 'sweep_y'
        if mode in FOLLOWING:
            off = cmd.get('offset_tag')
            if not (isinstance(off, (list, tuple)) and len(off) == 2) or cmd.get('z') is None:
                raise ValueError('hold / sweep_y / sweep_x need offset_tag [dx, dy] (tag frame) and z (world)')
            self.offset = np.array([float(v) for v in off])
            self.yaw_offset = float(cmd.get('yaw_offset', 0.0))
            self.z = float(cmd['z'])
            self.sweep = {**self.sweep_cfgs.get(mode, self.sweep_cfgs['sweep_y']), **(cmd.get('sweep') or {})}
            ax = np.asarray(self.sweep['axis'], dtype=float)
            if ax.shape != (2,) or np.linalg.norm(ax) < 1e-9:
                raise ValueError(f'sweep axis must be 2 numbers, not zero: {self.sweep["axis"]}')
            self.sweep['axis'] = (ax / np.linalg.norm(ax)).tolist()
        if mode == 'off':
            self.kf.reset()
            self.t_det, self.n_run = None, 0
        self.mode = mode
        self.state = 'wait' if mode in FOLLOWING else mode
        self.t_start = float(t)
        self.cmd_p = self.cmd_yaw = self.t_cmd = None
        if mode in FOLLOWING and cmd.get('p_start') is not None:
            self.cmd_p = np.array([float(v) for v in cmd['p_start']])
            self.cmd_p[2] = self.z
            self.cmd_yaw, self.t_cmd = float(cmd.get('yaw_start', 0.0)), float(t)
        self.slewing = False

    def on_detection(self, t, p_plate, yaw_plate):
        """Accepted tag detection: plate position (world) and heading [rad] at camera frame time t."""
        if self.t_det is not None and t - self.t_det > self.reinit_after and self.kf.ready:
            self.kf.reset()
            self.n_run = 0
            self.counts['reinit'] += 1
        res = self.kf.update(t, [p_plate[0], p_plate[1], yaw_plate], float(p_plate[2]))
        if res in ('init', 'ok'):
            self.t_det = t
            self.n_run += 1
            self.counts['detections'] += 1
        elif res == 'outlier':
            self.counts['outliers'] += 1
        else:
            self.counts['old'] += 1
        return res

    # -- output --
    def offset_at(self, t):
        """Offset (tag frame) and its rate at time t (sweep: triangle along the axis)."""
        if self.mode not in SWEEPS:
            return self.offset.copy(), np.zeros(2)
        sw = self.sweep
        s, sign = triangle(float(sw['speed']) * (t - self.t_start), float(sw['amplitude']))
        ax = np.asarray(sw['axis'])
        return self.offset + s * ax, sign * float(sw['speed']) * ax

    def desired(self, t):
        """Target from the filter at time t: (p [3], v [3], yaw)."""
        x, y, yaw, vx, vy, r = self.kf.peek(t)
        off, doff = self.offset_at(t)
        c, s = math.cos(yaw), math.sin(yaw)
        Ro = np.array([c * off[0] - s * off[1], s * off[0] + c * off[1]])
        Rdo = np.array([c * doff[0] - s * doff[1], s * doff[0] + c * doff[1]])
        p = np.array([x + Ro[0], y + Ro[1], self.z])
        v = np.array([vx - r * Ro[1] + Rdo[0], vy + r * Ro[0] + Rdo[1], 0.0])
        return p, v, wrap(yaw + self.yaw_offset)

    def setpoint(self, t):
        """Setpoint for time t: dict(t, p, v, yaw, state) or None (no setpoint: wait / off / observe)."""
        if self.mode not in FOLLOWING:
            return None
        lost = math.inf if self.t_det is None else t - self.t_det
        if self.state == 'wait':
            if not (self.kf.ready and self.n_run >= self.n_init and lost <= self.predict_timeout):
                return None
            self.state, self.slewing = 'follow', True
        if lost > self.predict_timeout:
            if self.state != 'hold':
                self.state = 'hold'
                self.counts['holds'] += 1
            return self._out(t, self.cmd_p, np.zeros(3), self.cmd_yaw)
        if self.state == 'hold':
            if self.n_run < self.n_init:
                return self._out(t, self.cmd_p, np.zeros(3), self.cmd_yaw)
            self.slewing = True
        self.state = 'follow' if lost <= 0.1 else 'predict'          # 0.1 s = 3 camera frames without the tag
        p, v, yaw = self.desired(t)
        if self.slewing and self.cmd_p is not None:
            dt = max(0.0, t - self.t_cmd)
            base = self.cmd_p + v * dt                       # previous target carried with the feedforward
            err = p - base
            n = float(np.linalg.norm(err[:2]))
            step = self.slew_speed * dt
            if n > step:
                p = base.copy()
                p[:2] += err[:2] * (step / n)
                p[2] = self.z
                v = v.copy()
                v[:2] += err[:2] / n * self.slew_speed
            else:
                self.slewing = False
        elif self.slewing:
            self.slewing = False
        return self._out(t, p, v, yaw)

    def _out(self, t, p, v, yaw):
        if p is None:
            return None
        self.cmd_p, self.cmd_yaw, self.t_cmd = np.asarray(p, dtype=float).copy(), yaw, t
        return {'t': t, 'p': [float(a) for a in p], 'v': [float(a) for a in v], 'yaw': float(yaw), 'state': self.state,
                'slewing': self.slewing}
