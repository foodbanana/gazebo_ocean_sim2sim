"""Actor input measurements of the drone_grasp_rl v2 policy, ported for one Gazebo environment (batch size 1).

Sources (drone_grasp_rl, branch feat/grasp-task): ``tasks/grasp_v2/mdp/sensors.py`` (``drone_estimate``,
``base_measurement``, ``DelayLine``, ``Dropouts``, ``imu_hp_kernels``) and ``assets/base_imu.py`` (``GzImuNoise``,
``AhrsAttitudeNoise``). The code follows them line by line; what differs for Gazebo is only where the inputs come from:

- :class:`DroneEstimateModel` ("model" source): the Isaac measurement model on the Gazebo true drone and arm state
  (view geometry, noise, calibration offset, delay, random losses), as the policy saw it in training.
- :class:`DroneEstimateAruco` ("aruco" source): the same 13 values from ArUco detections in the Gazebo wrist image
  (``aruco.py``), with their real capture times: no added noise, the losses are the detector's.
- :class:`BaseMeasurement`: L1 (motion capture model), L1 truth (no noise, delay or losses) or L2 (AHRS + gyro model,
  IMU high-pass heave / yaw), on the Gazebo true base pose relative to the rest frame (the node's ``RestFrame``).

All tensors are (1, ...) float32 like the Isaac code's (N, ...).
"""
import math

import torch

from . import rot

# ---------------------------------------------------------------------------------------------------------------
# defaults of the term functions (sensors.py __call__ signatures); the run's env.yaml params override them
DRONE_ESTIMATE_DEFAULTS = dict(
    delay=(0.033, 0.080), noise_scale=(0.5, 1.5), sigma_lat=(0.0005, 0.003), sigma_los=(0.001, 0.015),
    calib_pos=0.002, calib_rot=math.radians(0.3), vel_noise=(0.01, 0.03), vel_noise_r=0.03,
    yaw_noise=(math.radians(0.5), math.radians(2.0)), yaw_offset=math.radians(1.0), drop_prob=(0.0, 0.01),
    drop_steps=(1, 10), max_age=1.0, zero_rate=False, camera='d456', drone_marker='spry_plus',
    view_depth=(0.08, 1.5), view_max_angle=math.radians(70.0), view_margin_px=2.0, view_occlude_dist=0.0,
    realistic='off', student_drop_prob=(0.0, 0.0), student_blackout_prob=0.0)
BASE_MEASUREMENT_DEFAULTS = dict(
    l2_prob=0.5, mocap_delay=(0.005, 0.025), mocap_pos_noise=(0.0002, 0.001),
    mocap_rot_noise=(math.radians(0.02), math.radians(0.1)), mocap_calib_pos=0.002,
    mocap_calib_rot=math.radians(0.2), mocap_drop_prob=(0.0, 0.01), mocap_drop_steps=(1, 6),
    imu_delay=(0.005, 0.020), ahrs_model='ahrs', imu_model='gazebo', l2_imu=False, imu_hp_hz=0.05,
    imu_hp_seconds=32.0, imu_hp_history=9.0)
L1_TRUTH = dict(mocap_delay=(0.0, 0.0), mocap_pos_noise=(0.0, 0.0), mocap_rot_noise=(0.0, 0.0), mocap_calib_pos=0.0,
                mocap_calib_rot=0.0, mocap_drop_prob=(0.0, 0.0), imu_delay=(0.0, 0.0), imu_model='none',
                ahrs_model='none')
"""Overrides of the 'L1 truth' base input: the true base pose, velocity and angular velocity, without delay."""

# assets/cameras.py D456 color (640 x 480) and sensors.WRIST_COLOR_OPTICAL_OFFSET; assets/drone_markers.py spry_plus
D456 = dict(fx=386.4129, fy=386.0544, cx=325.2080, cy=242.7554, width=640, height=480)
WRIST_COLOR_OPTICAL_OFFSET = (0.02135, -0.0115, 0.0)
"""Color optical centre in the ``wrist_camera`` link (ROS camera_link axes: x out of the lens, y left, z up) [m]."""
SPRY_MARKER = dict(frame_xyz=(0.0, 0.0, -0.025904092219968738), size=0.03)
"""SPRY+ ArUco marker under the body (drone_grasp_rl MARKERS['spry_plus'][0]): black square centre in the body frame
[m] and its edge [m]; the marker faces down (body -z)."""

IMU_NOISE_MODELS = {
    'none': None,
    'gazebo': {'gyro': dict(mean=0.0, stddev=0.009, bias_mean=0.00075, bias_stddev=0.005,
                            dynamic_bias_stddev=0.00002, dynamic_bias_correlation_time=400.0, precision=0.00025),
               'accel': dict(mean=0.0, stddev=0.021, bias_mean=0.05, bias_stddev=0.0075,
                             dynamic_bias_stddev=0.000375, dynamic_bias_correlation_time=175.0, precision=0.005)},
}
ATTITUDE_NOISE_MODELS = {
    'none': None,
    'ahrs': {'tilt': dict(stddev=math.radians(0.05), bias_stddev=math.radians(0.2), drift_stddev=math.radians(0.2),
                          drift_correlation_time=100.0),
             'yaw': dict(stddev=math.radians(0.1), bias_stddev=math.radians(1.0), drift_stddev=math.radians(1.0),
                         drift_correlation_time=300.0)},
}


def merged(defaults, params, extra=None):
    p = dict(defaults)
    p.update({k: v for k, v in (params or {}).items() if not (isinstance(v, dict) and 'name' in v)})  # skip cfg refs
    p.update(extra or {})
    return p


class Rng:
    """Seeded torch generator (one per measurement model, so the draws do not depend on each other)."""

    def __init__(self, seed):
        self.g = torch.Generator().manual_seed(int(seed) & 0x7FFFFFFFFFFFFFFF)

    def rand(self, *s):
        return torch.rand(*s, generator=self.g)

    def randn(self, *s):
        return torch.randn(*s, generator=self.g)

    def uniform(self, lo, hi, n=1):
        return lo + (hi - lo) * self.rand(n)

    def randint(self, lo, hi, n=1):
        return torch.randint(lo, hi, (n,), generator=self.g)


class DelayLine:
    """sensors.DelayLine for one env: history at the policy rate, read with a fractional delay [steps]."""

    def __init__(self, dim, max_delay_steps):
        self.buf = torch.zeros(int(math.ceil(max_delay_steps)) + 2, 1, dim)
        self.ptr = 0
        self.count = torch.zeros(1, dtype=torch.long)

    def reset(self):
        self.count[:] = 0

    def push(self, x):
        self.ptr = (self.ptr + 1) % self.buf.shape[0]
        self.buf[self.ptr] = x
        self.count = (self.count + 1).clamp(max=self.buf.shape[0])

    def read(self, delay_steps):
        avail = (self.count - 1).clamp(min=0)
        d = torch.minimum(delay_steps, avail.float())
        k = d.floor().long()
        f = (d - k).unsqueeze(-1)
        k1 = torch.minimum(k + 1, avail)
        h = self.buf.shape[0]
        a = self.buf[(self.ptr - k) % h, torch.arange(1)]
        b = self.buf[(self.ptr - k1) % h, torch.arange(1)]
        return a + f * (b - a)


class Dropouts:
    """sensors.Dropouts for one env."""

    def __init__(self, rng):
        self.rng = rng
        self.left = torch.zeros(1, dtype=torch.long)

    def reset(self):
        self.left[:] = 0

    def step(self, p, steps):
        start = (self.left == 0) & (self.rng.rand(1) < p)
        dur = self.rng.randint(steps[0], steps[1] + 1)
        self.left = torch.where(start, dur, (self.left - 1).clamp(min=0))
        return self.left == 0


def piecewise(x, pts):
    xs = torch.tensor([a for a, _ in pts], dtype=x.dtype)
    ys = torch.tensor([b for _, b in pts], dtype=x.dtype)
    i = torch.searchsorted(xs, x.contiguous()).clamp(1, len(pts) - 1)
    f = ((x - xs[i - 1]) / (xs[i] - xs[i - 1])).clamp(0.0, 1.0)
    return ys[i - 1] + f * (ys[i] - ys[i - 1])


def _assemble(held, valid, age, max_age, zero_rate):
    """sensors.drone_estimate._assemble: (1, 13) e^B, e^T, rate, valid, age, yaw sin/cos."""
    out = torch.cat([held, valid.float()[:, None], age.clamp(max=max_age)[:, None]], dim=-1)
    out = torch.cat([out[:, :9], out[:, 11:13], out[:, 9:11]], dim=-1)
    if zero_rate:
        out[:, 6:9] = 0.0
    return out


# ---------------------------------------------------------------------------------------------------------------
def marker_view(cam_pos_w, cam_quat_w, drone_pos_w, drone_quat_w, intr=D456, marker=SPRY_MARKER):
    """sensors.drone_estimate.marker_view: depth along the optical axis [m], pixel centre (u, v), half the black square
    [px], cosine between the marker normal and the direction to the camera; each (1,). ``cam_*`` = the
    ``wrist_camera`` link pose (camera_link axes)."""
    off = torch.tensor([WRIST_COLOR_OPTICAL_OFFSET])
    center = cam_pos_w + rot.quat_apply(cam_quat_w, off)
    m = drone_pos_w + rot.quat_apply(drone_quat_w, torch.tensor([marker['frame_xyz']]))
    v = rot.quat_apply_inverse(cam_quat_w, m - center)
    z = v[:, 0].clamp(min=1e-4)
    u_px = intr['cx'] - intr['fx'] * v[:, 1] / z
    v_px = intr['cy'] - intr['fy'] * v[:, 2] / z
    normal = rot.quat_apply(drone_quat_w, torch.tensor([[0.0, 0.0, -1.0]]))
    to_cam = torch.nn.functional.normalize(center - m, dim=-1)
    return v[:, 0], u_px, v_px, intr['fx'] * (marker['size'] / 2.0) / z, (normal * to_cam).sum(-1)


def marker_seen(view, p, intr=D456):
    """sensors.drone_estimate.marker_seen from :func:`marker_view` and the term params."""
    depth, u_px, v_px, half, cos = view
    half = half + p['view_margin_px']
    w, h = intr['width'], intr['height']
    in_image = (u_px - half >= 0) & (u_px + half <= w) & (v_px - half >= 0) & (v_px + half <= h)
    in_range = (depth >= p['view_depth'][0]) & (depth <= p['view_depth'][1])
    return in_image & in_range & (cos >= math.cos(p['view_max_angle']))


class DroneEstimateModel:
    """sensors.drone_estimate with ``realistic`` off (the view of t9's training): Isaac measurement model on the true
    state. :meth:`step` takes the undelayed truth of this policy step, (1, 17): e^B 3, rate 3, yaw (sin, cos) 2,
    camera-to-drone line in the base frame 3, TCP quaternion in the base frame 4, marker seen 1, seen (realistic) 1."""

    DIM = 13

    def __init__(self, params, dt, seed=0):
        self.p = merged(DRONE_ESTIMATE_DEFAULTS, params)
        if self.p['realistic'] != 'off':
            # the finger mask and the 1280 x 800 detection table are not ported: the plain view is used
            self.p['realistic'] = 'off'
            self.realistic_dropped = True
        else:
            self.realistic_dropped = False
        self.dt = dt
        self.rng = Rng(seed)
        self.line = DelayLine(17, self.p['delay'][1] / dt)
        self.drops = Dropouts(self.rng)
        self.occluded = torch.zeros(1, dtype=torch.bool)
        self.reset()

    def reseed(self, seed):
        self.rng.g.manual_seed(int(seed) & 0x7FFFFFFFFFFFFFFF)

    def reset(self):
        p, r = self.p, self.rng
        self.delay = r.uniform(*p['delay']) / self.dt
        self.scale = r.uniform(*p['noise_scale'])
        self.calib_pos = p['calib_pos'] * r.randn(1, 3)
        self.calib_rot = p['calib_rot'] * r.randn(1, 3)
        self.vel_noise = r.uniform(*p['vel_noise'])
        self.yaw_noise = r.uniform(*p['yaw_noise'])
        self.yaw_offset = p['yaw_offset'] * r.randn(1)
        self.drop_prob = r.uniform(*p['drop_prob'])
        self.line.reset()
        self.drops.reset()
        self.held = torch.zeros(1, 11)
        self.age = torch.zeros(1)
        self.occluded[:] = False
        self.out = torch.zeros(1, self.DIM)
        self.valid = torch.zeros(1, dtype=torch.bool)

    def step(self, truth, first):
        p, r = self.p, self.rng
        first = torch.tensor([bool(first)])
        if p['view_occlude_dist'] > 0.0:
            self.occluded |= truth[:, :3].norm(dim=-1) < p['view_occlude_dist']
            truth = truth.clone()
            truth[:, 15] = truth[:, 15] * (~self.occluded).float()
        self.line.push(truth)
        x = self.line.read(self.delay)
        e_b, rate, yaw_sc, los, tcp_qb, seen = x[:, :3], x[:, 3:6], x[:, 6:8], x[:, 8:11], x[:, 11:15], x[:, 15]
        tcp_qb = torch.nn.functional.normalize(tcp_qb, dim=-1)
        rr = los.norm(dim=-1, keepdim=True).clamp(min=1e-3)
        u = los / rr
        s_lat = self.scale[:, None] * (p['sigma_lat'][0] + p['sigma_lat'][1] * rr)
        s_los = self.scale[:, None] * (p['sigma_los'][0] + p['sigma_los'][1] * rr)
        xi = r.randn(1, 3)
        noise = s_lat * (xi - (xi * u).sum(-1, keepdim=True) * u) + s_los * r.randn(1, 1) * u
        calib = rot.quat_apply(tcp_qb, self.calib_pos) + torch.linalg.cross(
            rot.quat_apply(tcp_qb, self.calib_rot), los, dim=-1)
        e_b = e_b + noise + calib
        e_t = rot.quat_apply_inverse(tcp_qb, e_b)
        rate = rate + (self.vel_noise[:, None] + p['vel_noise_r'] * rr) * r.randn(1, 3)
        yaw = torch.atan2(yaw_sc[:, 0], yaw_sc[:, 1]) + self.yaw_offset + self.yaw_noise * r.randn(1)
        meas = torch.cat([e_b, e_t, rate, torch.sin(2.0 * yaw)[:, None], torch.cos(2.0 * yaw)[:, None]], dim=-1)
        ok = self.drops.step(self.drop_prob, p['drop_steps']) & ~first
        valid = (seen > 0.5) & ok
        self.held = torch.where(valid[:, None], meas, torch.where(first[:, None], torch.zeros_like(meas), self.held))
        self.age = torch.where(valid, self.delay * self.dt, torch.where(first, 0.0, self.age + self.dt))
        self.line.count.masked_fill_(first, 0)
        self.valid = valid
        self.out = _assemble(self.held, valid, self.age, p['max_age'], p['zero_rate'])
        return self.out


class DroneEstimateAruco:
    """The 13 drone estimate values from ArUco detections in the wrist image (no model noise: the detector's own).

    :meth:`step` per policy step with the detections that arrived since the last step (each: capture time [s],
    e^B (3), e^T (3) and the drone yaw relative to the base [rad], all at the capture time, as the Isaac model's
    delayed truth). A step with a detection takes the newest one: valid 1, age = now - capture time. Without one the
    last values are held and the age grows by the step (Isaac: "a loss holds the last estimate"). The rate of e^B is
    the least-squares slope of the detections of the last ``rate_window`` s (at least 2, else the last rate is kept;
    the Isaac model's rate is the true rate plus white noise)."""

    DIM = 13

    def __init__(self, params, dt, rate_window=0.1):
        self.p = merged(DRONE_ESTIMATE_DEFAULTS, params)
        self.dt = dt
        self.rate_window = rate_window
        self.reset()

    def reset(self):
        self.held = torch.zeros(1, 11)
        self.age = torch.zeros(1)
        self.hist = []  # (t, e_b)
        self.rate = torch.zeros(1, 3)
        self.out = torch.zeros(1, self.DIM)
        self.valid = torch.zeros(1, dtype=torch.bool)

    def step(self, detections, now, first):
        if first:
            self.reset()
            detections = []  # Isaac: no measurement on the first step of an episode
        valid = bool(detections)
        if valid:
            for d in detections:
                self.hist.append((d['t'], torch.tensor(d['e_b'], dtype=torch.float32)))
            t_new = detections[-1]['t']
            self.hist = [(t, e) for t, e in self.hist if t >= t_new - self.rate_window - 1e-6]
            if len(self.hist) >= 2:
                ts = torch.tensor([t for t, _ in self.hist], dtype=torch.float64)
                es = torch.stack([e for _, e in self.hist]).double()
                tc = ts - ts.mean()
                self.rate = ((tc[:, None] * (es - es.mean(0))).sum(0) / (tc * tc).sum()).float()[None]
            d = detections[-1]
            yaw = float(d['yaw'])
            self.held = torch.cat([torch.tensor([d['e_b']], dtype=torch.float32),
                                   torch.tensor([d['e_t']], dtype=torch.float32), self.rate,
                                   torch.tensor([[math.sin(2 * yaw), math.cos(2 * yaw)]])], dim=-1)
            self.age = torch.tensor([max(0.0, now - t_new)])
        elif not first:
            self.age = self.age + self.dt
        self.valid = torch.tensor([valid])
        self.out = _assemble(self.held, self.valid, self.age, self.p['max_age'], self.p['zero_rate'])
        return self.out


# ---------------------------------------------------------------------------------------------------------------
class GzImuNoise:
    """assets/base_imu.GzImuNoise for one env: (1, 6) gyro xyz, accel xyz."""

    def __init__(self, model, rng):
        spec = IMU_NOISE_MODELS[model] if isinstance(model, str) else model
        self.enabled, self.rng = spec is not None, rng
        if not self.enabled:
            return

        def axes(key):
            return torch.tensor([spec['gyro'][key]] * 3 + [spec['accel'][key]] * 3)

        self.mean, self.std = axes('mean'), axes('stddev')
        self.bias_mean, self.bias_std = axes('bias_mean'), axes('bias_stddev')
        self.dyn_std, self.tau = axes('dynamic_bias_stddev'), axes('dynamic_bias_correlation_time')
        self.precision = axes('precision')
        self.bias = torch.zeros(1, 6)
        self.reset_bias()

    def reset_bias(self):
        if not self.enabled:
            return
        b = self.bias_mean + self.bias_std * self.rng.randn(1, 6)
        sign = torch.where(self.rng.rand(1, 6) < 0.5, -1.0, 1.0)
        self.bias = sign * b

    def __call__(self, clean, dt):
        if not self.enabled:
            return clean
        decay = torch.exp(-dt / self.tau)
        s_d = torch.sqrt(-(self.dyn_std ** 2) * self.tau / 2 * torch.expm1(-2 * dt / self.tau))
        self.bias = decay * self.bias + s_d * self.rng.randn(1, 6)
        out = clean + self.bias + self.mean + self.std * self.rng.randn(1, 6)
        return torch.where(self.precision > 0, torch.round(out / self.precision) * self.precision, out)


class AhrsAttitudeNoise:
    """assets/base_imu.AhrsAttitudeNoise for one env."""

    def __init__(self, model, rng):
        spec = ATTITUDE_NOISE_MODELS[model] if isinstance(model, str) else model
        self.enabled, self.rng = spec is not None, rng
        if not self.enabled:
            return

        def axes(key):
            return torch.tensor([spec['tilt'][key]] * 2 + [spec['yaw'][key]])

        self.std, self.bias_std = axes('stddev'), axes('bias_stddev')
        self.drift_std, self.tau = axes('drift_stddev'), axes('drift_correlation_time')
        self.reset_bias()

    def reset_bias(self):
        if not self.enabled:
            return
        self.bias = self.bias_std * self.rng.randn(1, 3)
        self.drift = self.drift_std * self.rng.randn(1, 3)

    def __call__(self, quat, dt):
        if not self.enabled:
            return quat
        decay = torch.exp(-dt / self.tau)
        self.drift = decay * self.drift + self.drift_std * torch.sqrt(1 - decay ** 2) * self.rng.randn(1, 3)
        rpy = rot.quat_to_rpy(quat) + self.bias + self.drift + self.std * self.rng.randn(1, 3)
        return rot.quat_from_matrix(rot.rpy_to_matrix(rpy)).float()


def imu_hp_kernels(dt, cutoff_hz, seconds):
    """sensors.imu_hp_kernels: FIR taps (newest first) r, g2, g1, each times dt."""
    w = 2.0 * math.pi * cutoff_hz
    t = torch.arange(int(round(seconds / dt)), dtype=torch.float64) * dt
    e = torch.exp(-w * t)
    r = e * (3 * w - 3 * w ** 2 * t + 0.5 * w ** 3 * t ** 2) * dt
    r[0] *= 0.5
    r = r / r.sum()
    g2 = e * (t - 0.5 * w * t ** 2) * dt
    g1 = e * (1.0 - 2.0 * w * t + 0.5 * w ** 2 * t ** 2) * dt
    return r.float(), g2.float(), g1.float()


class BaseMeasurement:
    """sensors.base_measurement for one env at a fixed level: ``"L1"``, ``"L1_truth"`` (L1 without noise, delay or
    losses, gyro without noise) or ``"L2"``. (1, 14): gravity in the base frame 3, yaw from the rest pose 1, position
    from the rest pose in the rest frame 3, its velocity 3, angular velocity in the base frame 3, mode (0 L1, 1 L2).

    :meth:`step` takes the true base pose in the rest frame (position (1, 3), quaternion (1, 4)) and the true angular
    velocity in the base frame (1, 3). L2 heave / yaw (``l2_imu``): the high-pass of the true heave and yaw history
    plus the filtered IMU white noise, as in Isaac; the history before the episode is the real Gazebo past, given to
    :meth:`reset` (``past``: (2, L) heave [m], yaw [rad] in the rest frame, oldest first, ending at the reset)."""

    DIM = 14
    LEVELS = ('L2', 'L1', 'L1_truth', 'L2_imu', 'L2_deploy')
    IMU_LEVELS = ('L2_imu', 'L2_deploy')
    """L2_imu: heave, heave velocity, yaw and angular velocity from the Gazebo IMU sensor (:mod:`.base_imu`), the tilt
    as L2 (AHRS model on the true attitude). L2_deploy: also the tilt from the IMU (complementary filter): nothing from
    the ground truth, as on the real robot. Both take :meth:`step`'s ``imu`` (:meth:`.base_imu.ImuBaseEstimator.output`
    at the step)."""

    def __init__(self, params, dt, level, seed=0):
        if level not in self.LEVELS:
            raise ValueError(f'base level must be one of {self.LEVELS}: {level}')
        self.level = level
        self.imu_level = level in self.IMU_LEVELS
        self.p = merged(BASE_MEASUREMENT_DEFAULTS, params, L1_TRUTH if level == 'L1_truth' else None)
        self.dt = dt
        self.rng = Rng(seed)
        self.l2 = torch.tensor([level.startswith('L2')])
        self.ahrs = AhrsAttitudeNoise(self.p['ahrs_model'], self.rng)
        self.gyro = GzImuNoise(self.p['imu_model'], self.rng)
        max_delay = max(self.p['mocap_delay'][1], self.p['imu_delay'][1])
        self.line = DelayLine(10, max_delay / dt)
        self.drops = Dropouts(self.rng)
        self.l2_imu = bool(self.p['l2_imu'])
        if self.l2_imu:
            r, g2, g1 = imu_hp_kernels(dt, self.p['imu_hp_hz'], self.p['imu_hp_seconds'])
            m = self.p['imu_model']
            spec = IMU_NOISE_MODELS[m] if isinstance(m, str) else m
            noise_on = spec is not None   # L1 truth: no IMU noise in the heave / yaw estimate either
            spec = spec or IMU_NOISE_MODELS['gazebo']
            self.hp_m = r.numel()
            self.hp_r = r.flip(0)
            self.hp_g = (torch.stack([g2 * spec['accel']['stddev'], g1 * spec['gyro']['stddev']]).flip(1)
                         * float(noise_on))
            self.hp_extra = int(round(self.p['imu_hp_history'] / dt))
        self.reset()

    @property
    def history_length(self):
        """Samples of :meth:`reset`'s ``past`` (L2 with l2_imu)."""
        return self.hp_m + self.hp_extra if self.l2_imu else 0

    def reseed(self, seed):
        self.rng.g.manual_seed(int(seed) & 0x7FFFFFFFFFFFFFFF)

    def reset(self, past=None):
        p, r = self.p, self.rng
        self.mocap_delay = r.uniform(*p['mocap_delay']) / self.dt
        self.imu_delay = r.uniform(*p['imu_delay']) / self.dt
        self.pos_noise = r.uniform(*p['mocap_pos_noise'])
        self.rot_noise = r.uniform(*p['mocap_rot_noise'])
        self.calib_pos = p['mocap_calib_pos'] * r.randn(1, 3)
        self.calib_rot = p['mocap_calib_rot'] * r.randn(1, 3)
        self.drop_prob = r.uniform(*p['mocap_drop_prob'])
        self.ahrs.reset_bias()
        self.gyro.reset_bias()
        self.line.reset()
        self.drops.reset()
        self.held = torch.tensor([[0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0]])
        self.has_pose = torch.zeros(1, dtype=torch.bool)
        self.prev_pos = torch.zeros(1, 3)
        self.vel = torch.zeros(1, 3)
        self.l2_est = torch.zeros(1, 2)
        self.l2_vz = torch.zeros(1)
        self.q_ahrs = torch.tensor([[0.0, 0.0, 0.0, 1.0]])
        if self.l2_imu:
            n = self.hp_m + self.hp_extra
            x = torch.zeros(1, 2, n)
            if past is not None:
                past = torch.as_tensor(past, dtype=torch.float32)
                k = min(n, past.shape[1])
                x[0, :, n - k:] = past[:, past.shape[1] - k:]
                x[0, :, :n - k] = past[:, :1]  # older than the record: the oldest sample
            self.hp_x = x
            self.hp_w = r.randn(1, 2, n)
        self.out = torch.zeros(1, self.DIM)

    @staticmethod
    def _gravity(q):
        return rot.quat_apply_inverse(q, torch.tensor([[0.0, 0.0, -1.0]]))

    def step(self, p_rest, q_rest, w_b, first, imu=None):
        p, r, dt = self.p, self.rng, self.dt
        if self.imu_level and imu is None:
            raise ValueError(f'base level {self.level} needs the IMU estimate')
        first = torch.tensor([bool(first)])
        self.line.push(torch.cat([p_rest, q_rest, w_b], dim=-1))
        x = self.line.read(self.mocap_delay)
        q_m = rot.quat_mul(torch.nn.functional.normalize(x[:, 3:7], dim=-1),
                           rot.small_rotation(self.calib_rot + self.rot_noise[:, None] * r.randn(1, 3)))
        p_m = x[:, :3] + self.calib_pos + self.pos_noise[:, None] * r.randn(1, 3)
        seen = self.drops.step(self.drop_prob, p['mocap_drop_steps']) & ~first
        meas = torch.cat([p_m, q_m], dim=-1)
        start = seen & ~self.has_pose
        self.prev_pos = torch.where(start[:, None], p_m, self.prev_pos)
        self.vel = torch.where(seen[:, None], (p_m - self.prev_pos) / dt, self.vel)
        self.prev_pos = torch.where(seen[:, None], p_m, self.prev_pos)
        self.held = torch.where(seen[:, None], meas, self.held)
        self.has_pose |= seen
        l1_q = self.held[:, 3:7]
        l1_yaw = rot.wrap_to_pi(rot.euler_xyz_from_quat(l1_q)[2])

        y = self.line.read(self.imu_delay)
        q_imu = torch.nn.functional.normalize(y[:, 3:7], dim=-1)
        # Isaac applies the AHRS error to the world attitude q_rest * q_imu and turns back to the rest frame. The rest
        # frame is a yaw rotation, which only adds to the Z-Y-X yaw angle, so applying the per-angle errors in the
        # rest frame gives the same attitude
        self.q_ahrs = self.ahrs(q_imu, dt)
        gyro = self.gyro(torch.cat([y[:, 7:10], torch.zeros(1, 3)], dim=-1), dt)[:, :3]
        if self.imu_level:
            gyro = torch.as_tensor(imu['gyro_b'], dtype=torch.float32).reshape(1, 3)

        l2_yaw = torch.zeros(1, 1)
        l2_pos, l2_vel = torch.zeros(1, 3), torch.zeros(1, 3)
        if self.l2_imu and self.imu_level:
            est = torch.tensor([[float(imu['heave']), float(imu['yaw'])]])
            self.l2_vz = torch.where(first, 0.0, (est[:, 0] - self.l2_est[:, 0]) / dt)
            self.l2_est = est
            l2_yaw = est[:, 1:2]
            l2_pos = torch.cat([torch.zeros(1, 2), est[:, :1]], dim=-1)
            l2_vel = torch.cat([torch.zeros(1, 2), self.l2_vz[:, None]], dim=-1)
        elif self.l2_imu:
            yaw_now = rot.wrap_to_pi(rot.euler_xyz_from_quat(q_imu)[2])
            x_now = torch.stack([y[:, 2], yaw_now], dim=-1)
            if not bool(first):
                self.hp_x = torch.cat([self.hp_x[:, :, 1:], x_now[..., None]], 2)
                self.hp_w = torch.cat([self.hp_w[:, :, 1:], r.randn(1, 2, 1)], 2)
            xs, ws = self.hp_x[:, :, -self.hp_m:], self.hp_w[:, :, -self.hp_m:]
            est = xs[:, :, -1] - (xs * self.hp_r).sum(-1) + (ws * self.hp_g).sum(-1)
            self.l2_vz = torch.where(first, 0.0, (est[:, 0] - self.l2_est[:, 0]) / dt)
            self.l2_est = est
            l2_yaw = est[:, 1:2]
            l2_pos = torch.cat([torch.zeros(1, 2), est[:, :1]], dim=-1)
            l2_vel = torch.cat([torch.zeros(1, 2), self.l2_vz[:, None]], dim=-1)

        l2 = self.l2[:, None]
        grav = torch.where(l2, self._gravity(self.q_ahrs), self._gravity(l1_q))
        if self.level == 'L2_deploy':
            grav = torch.as_tensor(imu['gravity_b'], dtype=torch.float32).reshape(1, 3)
        out = torch.cat([grav, torch.where(l2, l2_yaw, l1_yaw[:, None]), torch.where(l2, l2_pos, self.held[:, :3]),
                         torch.where(l2, l2_vel, self.vel), gyro, self.l2.float()[:, None]], dim=-1)
        self.line.count.masked_fill_(first, 0)
        keep = torch.ones(self.DIM, dtype=torch.bool)
        keep[-1] = False
        self.out = torch.where(first[:, None] & keep, 0.0, out)
        return self.out
