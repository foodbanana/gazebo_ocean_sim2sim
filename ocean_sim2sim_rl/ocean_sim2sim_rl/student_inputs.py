"""The image student's input groups (those of ``student_policy.GROUPS`` the run's student reads) for one Gazebo
environment, from the teacher's actor input parts (:class:`.agent.Agent`), the base measurement, and the wrist RGB-D
image.

Sources (drone_grasp_rl, ported line by line for batch size 1; what differs is only where the inputs come from):

- ``tasks/grasp_v2/mdp/future.py`` ``predicted_future`` -> :class:`BasePredictor`: the predictor slot (online AR(20)
  of the measured base channels, ``isaac_rl/predictor.py`` copied unchanged, plus the drone point held in the rest
  frame): ``student_future`` = e(tau) (48), ``student[future]`` = predicted base pose (36) + drone held flag (1).
  Its history at an episode start: Isaac (warm start) fills the past 8 s with the motion command plus the episode's
  measurement noise; here with the real Gazebo past (:func:`predictor_history`: the true base poses plus the same
  noise, or the IMU estimates for the IMU levels), as a predictor on the robot that runs all the time would have.
- ``tasks/grasp_v2/mdp/memory.py`` ``candidate_tokens`` and ``tasks/grasp_v2/quality.py`` (``CloseFeatures``,
  ``QualityNet``) -> :class:`CandidateTokens`: 9 waist grasp candidates x 7 (``student_memory``); the quality network
  ``isaac_rl/grasp_quality_v2.pt`` is copied unchanged by ``scripts/import_isaac_rl.py``.
- Isaac Lab ``CircularBuffer`` (observation history) -> :class:`History`: ``student_history`` (15, 37), the first step
  of an episode fills every row.
- ``tasks/grasp_v2/mdp/student_obs.py`` ``wrist_rgbd`` -> :func:`rgbd_image`: ``student_image`` (4, 96, 128).
- ``tasks/grasp_v2/mdp/image_aug.py`` ``wrist_rgbd_aug`` (``mode="train"``, the student's training augmentation) ->
  :class:`ImageAug`, optional (off by default: Isaac evaluates the student on the clean render): the whole-image part
  (color, pixel noise, blur, depth noise ~ z^2, holes, occluding rectangles), without the background replacement.

All tensors are (1, ...) float32 like the Isaac code's (N, ...), except the group outputs (no batch dimension).
"""
import math
from pathlib import Path

import numpy as np
import torch
import torch.nn.functional as F

from . import rot
from .isaac_rl.predictor import OnlineAR, at_offsets

# ---------------------------------------------------------------------------------------------------------------
# future.py predicted_future defaults (its __call__ signature); the run's env.yaml params override them
PREDICTOR_DEFAULTS = dict(
    interval=0.1, order=20, window=8.0, ridge=1e-4, clamp=0.5, horizon=1.5, tau_step=0.1,
    base_taus=(0.25, 0.5, 0.75, 1.0, 1.25, 1.5), base_lag=0.015, drone_tau=0.15, drone_model='hold',
    max_extrapolation=1.0, drone_term='drone', base_term='base', action_name='arm_action',
    motion_term='base_motion', zero_part=None, relative_to='held', drone_view='teacher')

# memory.py
M_CANDIDATES_MM = [(x, z) for z in (-15.0, -5.0, 5.0) for x in (-8.0, 0.0, 8.0)]
M_QUALITY_S = [0.895, 0.94, 0.895, 0.97, 1.0, 0.97, 0.89, 0.94, 0.89]
M_TOKEN_FEATURES = 7
QUALITY_FILE = Path(__file__).resolve().parent / 'isaac_rl' / 'grasp_quality_v2.pt'

# quality.py
N_TAU = 16
FEATURE_NAMES = (
    [f'e_{c}' for c in 'xyz'] + [f'rate_{c}' for c in 'xyz'] + ['valid', 'age']
    + [f'pred_{i}_{c}' for i in range(N_TAU) for c in 'xyz'] + ['pred_has'] + [f'base_{i}' for i in range(14)]
    + ['yaw_sin', 'yaw_cos'] + [f'tcp_v_{c}' for c in 'xyz'] + [f'lag_{c}' for c in 'xyz'])

# student_obs.py (STUDENT_DEPTH_MAX; assets/cameras.py D456.depth.min_z)
DEPTH_MIN, DEPTH_MAX = 0.29, 1.5


def _taus(horizon, tau_step):
    return [round(k * tau_step, 6) for k in range(int(round(horizon / tau_step)) + 1)]


def _rot(rpy):
    """(..., 3) roll, pitch, yaw -> (..., 3, 3) (future._rot: Isaac Lab quat_from_euler_xyz, matrix_from_quat)."""
    shape = rpy.shape[:-1]
    r = rpy.reshape(-1, 3)
    return rot.matrix_from_quat(rot.quat_from_euler_xyz(r[:, 0], r[:, 1], r[:, 2])).reshape(*shape, 3, 3)


# ---------------------------------------------------------------------------------------------------------------
class BasePredictor:
    """future.predicted_future for one env (no evaluation-time intervention). (1, 85) with the defaults: e(tau) at
    tau = 0, 0.1, .., 1.5 s in the arm base frame (16 x 3), the predicted base pose at ``base_taus`` (x, y, z from the
    rest pose, roll, pitch, yaw; 6 x 6), whether a drone point is held (1).

    :meth:`step` per policy step with the measured base channels (:func:`base_channels`), the TCP in the base frame
    and the drone estimate (13). ``stabilize``: the arm action's option (a) (``relative_to="held"`` then puts the TCP
    of now into the rest frame)."""

    def __init__(self, params, dt, stabilize):
        p = self.p = dict(PREDICTOR_DEFAULTS)
        unknown = set(params or {}) - set(p)
        if unknown:
            raise ValueError(f'predictor params {sorted(unknown)} are not known to ocean_sim2sim_rl')
        p.update(params or {})
        if p['drone_model'] not in ('hold', 'cv'):
            raise ValueError(f'predictor drone_model {p["drone_model"]}')
        if p['relative_to'] not in ('tcp_now', 'held'):
            raise ValueError(f'predictor relative_to {p["relative_to"]}')
        self.dt = dt
        self.stabilize = bool(stabilize)
        self.stride = max(1, round(p['interval'] / dt))
        self.interval = self.stride * dt
        window = int(round(p['window'] / self.interval))
        self.ar = OnlineAR(6, p['order'], window, self.stride, p['ridge'], 'cpu', clamp=p['clamp'])
        self.taus = torch.tensor(_taus(p['horizon'], p['tau_step']))
        self.base_taus = torch.tensor(p['base_taus'])
        reach = max(p['horizon'], max(p['base_taus'], default=0.0)) + p['base_lag']
        self.steps = int(math.ceil(reach / self.interval)) + 1
        self.n_tcp = int(math.ceil(0.15 / dt)) + 2
        self.n_e = 3 * len(self.taus)
        self.dim = self.n_e + 6 * len(self.base_taus) + 1
        self.reset()

    @property
    def history_length(self):
        """Policy-rate samples of :meth:`reset`'s ``history``: the fit window and the first step's sample."""
        return self.ar.length + 1

    def reset(self, history=None):
        """New episode. ``history``: (6, :attr:`history_length`) base channels, oldest first, the last column the first
        step's sample (None: the rest pose, Isaac's ramped start)."""
        n = self.history_length
        h = torch.zeros(6, n) if history is None else torch.as_tensor(history, dtype=torch.float32)
        if tuple(h.shape) != (6, n):
            raise ValueError(f'predictor history {tuple(h.shape)}, expected (6, {n})')
        self.ar.reset(torch.arange(6), h[:, :-1].clone())
        self.fill_now = h[None, :, -1].clone()
        self.tcp_hist = torch.zeros(1, self.n_tcp, 3)
        self.drone_r = torch.zeros(1, 3)
        self.drone_v = torch.zeros(1, 3)
        self.since = torch.zeros(1)
        self.has_drone = torch.zeros(1, dtype=torch.bool)
        self.first = True
        self.out = torch.zeros(1, self.dim)

    def step(self, ch, tcp, est):
        """ch (1, 6) measured base channels (ignored at the first step: the history's newest sample), tcp (1, 3), est
        (1, 13) drone estimate -> (1, dim)."""
        p, dt = self.p, self.dt
        first = torch.tensor([self.first])
        self.first = False
        base_lag = float(p['base_lag'])
        ch = torch.where(first[:, None], self.fill_now, torch.as_tensor(ch, dtype=torch.float32).reshape(1, 6))
        self.ar.push(ch.reshape(-1))
        buf = self.ar.buf.view(1, 6, -1)

        tcp = torch.as_tensor(tcp, dtype=torch.float32).reshape(1, 3)
        self.tcp_hist = torch.cat([self.tcp_hist[:, 1:], tcp[:, None]], dim=1)
        self.tcp_hist = torch.where(first[:, None, None], tcp[:, None].expand_as(self.tcp_hist), self.tcp_hist)

        est = torch.as_tensor(est, dtype=torch.float32).reshape(1, -1)
        valid = est[:, 9] > 0.5
        age = est[:, 10]
        n0 = torch.zeros(1, dtype=torch.long)
        kt = (age / dt).round().long().clamp(0, self.tcp_hist.shape[1] - 1)
        tcp_cap = self.tcp_hist[n0, -1 - kt]
        jb = ((age - base_lag) / dt).clamp(0.0, float(buf.shape[2] - 2))
        j0 = jb.floor().long()
        f = (jb - j0)[:, None]
        base_cap = buf[n0, :, -1 - j0] * (1.0 - f) + buf[n0, :, -2 - j0] * f
        p_new = base_cap[:, :3] + (_rot(base_cap[:, 3:]) @ (tcp_cap + est[:, :3])[..., None])[..., 0]
        alpha = 1.0 - math.exp(-dt / p['drone_tau'])
        if p['drone_model'] == 'cv':
            go = (self.since < p['max_extrapolation']).float()[:, None]
            self.drone_r = self.drone_r + go * self.drone_v * dt
            self.since = self.since + dt
            res = p_new - (self.drone_r - self.drone_v * age[:, None])
            beta = alpha * alpha / (2.0 - alpha)
            r_upd = torch.where(self.has_drone[:, None], self.drone_r + alpha * res, p_new + self.drone_v * 0.0)
            v_upd = torch.where(self.has_drone[:, None], self.drone_v + beta / dt * res, self.drone_v * 0.0)
            self.drone_r = torch.where(valid[:, None], r_upd, self.drone_r)
            self.drone_v = torch.where(valid[:, None], v_upd, self.drone_v)
            self.since = torch.where(valid, 0.0, self.since)
        else:
            upd = torch.where(self.has_drone[:, None], self.drone_r + alpha * (p_new - self.drone_r), p_new)
            self.drone_r = torch.where(valid[:, None], upd, self.drone_r)
        self.has_drone |= valid

        seq = self.ar.predict(self.steps)
        pose = at_offsets(seq, (self.taus + base_lag) / self.interval).view(1, 6, -1).transpose(1, 2)
        if p['relative_to'] == 'held' and self.stabilize:
            now = pose[:, 0]
            tcp_s = now[:, :3] + (_rot(now[:, 3:]) @ tcp[..., None])[..., 0]
            rel = (self.drone_r - tcp_s)[:, None].expand(-1, pose.shape[1], -1)
            e = (_rot(pose[..., 3:]).transpose(-1, -2) @ rel[..., None])[..., 0]
        else:
            rel = self.drone_r[:, None] - pose[..., :3]
            e = (_rot(pose[..., 3:]).transpose(-1, -2) @ rel[..., None])[..., 0] - tcp[:, None]
        e = torch.where(self.has_drone[:, None, None], e, 0.0)
        base_f = at_offsets(seq, (self.base_taus + base_lag) / self.interval).view(1, 6, -1).transpose(1, 2)
        if p['zero_part'] in ('e', 'all'):
            e = torch.zeros_like(e)
        if p['zero_part'] in ('base', 'all'):
            base_f = torch.zeros_like(base_f)
        self.out = torch.cat([e.flatten(1), base_f.flatten(1), self.has_drone.float()[:, None]], dim=-1)
        return self.out


def base_channels(b, imu=None):
    """The predictor's measured base channels (1, 6) (future.py step 1) from a stepped :class:`.measure.
    BaseMeasurement`: L1 the motion-capture pose (x, y, z, roll, pitch, yaw), L2 roll / pitch of the attitude (+ heave
    and yaw of the IMU estimate with ``l2_imu``, else 0). ``imu`` (base_imu output): L2_deploy takes the tilt from it,
    as its base input does."""
    rpy1 = rot.wrap_to_pi(torch.stack(rot.euler_xyz_from_quat(b.held[:, 3:7]), dim=-1))
    rpy2 = rot.wrap_to_pi(torch.stack(rot.euler_xyz_from_quat(b.q_ahrs), dim=-1))
    if b.level == 'L2_deploy':
        rpy2 = torch.tensor([[float(imu['roll']), float(imu['pitch']), 0.0]])
    ch1 = torch.cat([b.held[:, :3], rpy1], dim=-1)
    if b.l2_imu:
        ch2 = torch.cat([torch.zeros(1, 2), b.l2_est[:, :1], rpy2[:, :2], b.l2_est[:, 1:]], dim=-1)
    else:
        ch2 = torch.cat([torch.zeros(1, 3), rpy2[:, :2], torch.zeros(1, 1)], dim=-1)
    return torch.where(b.l2[:, None], ch2, ch1)


def l2_history(b, length):
    """sensors.base_measurement.l2_history for a :class:`.measure.BaseMeasurement` after its reset: the L2 heave and
    yaw estimates (2, length) of the last ``length`` steps, oldest first."""
    assert b.l2_imu and length <= b.hp_extra + 1, length
    x = b.hp_x[:, :, -(b.hp_m + length - 1):]
    w = b.hp_w[:, :, -(b.hp_m + length - 1):]
    r = b.hp_r.expand(2, 1, -1)
    est = x[:, :, b.hp_m - 1:] - torch.nn.functional.conv1d(x, r, groups=2)
    return (est + torch.nn.functional.conv1d(w, b.hp_g[:, None], groups=2))[0]


def predictor_history(b, poses, imu=None):
    """The predictor's history at an episode start (future._fill with the real past in place of the motion command).

    b: the episode's :class:`.measure.BaseMeasurement` after its reset (its noise draws and, for L2 with l2_imu, the
    heave / yaw history). poses: (L, 7) true base poses in the rest frame (x, y, z, quaternion xyzw), one per policy
    step, oldest first, the last the first step's (L = :attr:`BasePredictor.history_length`). imu: (L, 4) the IMU
    estimate at the same steps (heave, yaw, roll, pitch) for the IMU levels.

    L1: the poses + the episode's calibration offset + white noise of its noise levels (as Isaac). L2: position and
    yaw 0, roll / pitch with the noise, heave / yaw from l2_history (L2) or the IMU estimate (L2_imu); L2_deploy all
    four from the IMU estimate."""
    poses = torch.as_tensor(poses, dtype=torch.float32)
    n = poses.shape[0]
    rpy = torch.stack(rot.euler_xyz_from_quat(poses[:, 3:7]), dim=-1)
    hist = torch.cat([poses[:, :3], rpy], dim=-1).T.clone()            # (6, L)
    noise = b.rng.randn(6, n)
    noise[:3] *= float(b.pos_noise.reshape(-1)[0])
    noise[3:] *= float(b.rot_noise.reshape(-1)[0])
    hist = hist + noise
    hist[:3] += b.calib_pos.reshape(3, 1)
    if bool(b.l2[0]):
        hist[:3] = 0.0
        hist[5] = 0.0
        if b.imu_level:
            imu = torch.as_tensor(imu, dtype=torch.float32)
            hist[2], hist[5] = imu[:, 0], imu[:, 1]
            if b.level == 'L2_deploy':
                hist[3], hist[4] = imu[:, 2], imu[:, 3]
        elif b.l2_imu:
            est = l2_history(b, n)
            hist[2], hist[5] = est[0], est[1]
    return hist


# ---------------------------------------------------------------------------------------------------------------
class QualityNet(torch.nn.Module):
    """quality.QualityNet: normalized inputs -> MLP -> logit of the success probability."""

    def __init__(self, n_in=len(FEATURE_NAMES), hidden=(128, 64)):
        super().__init__()
        self.register_buffer('mean', torch.zeros(n_in))
        self.register_buffer('std', torch.ones(n_in))
        layers, k = [], n_in
        for h in hidden:
            layers += [torch.nn.Linear(k, h), torch.nn.ELU()]
            k = h
        layers.append(torch.nn.Linear(k, 1))
        self.net = torch.nn.Sequential(*layers)

    def forward(self, x):
        return self.net((x - self.mean) / self.std).squeeze(-1)

    def prob(self, x):
        return torch.sigmoid(self.forward(x))


def load_quality(path=QUALITY_FILE):
    data = torch.load(path, map_location='cpu', weights_only=False)
    net = QualityNet(data['n_in'], tuple(data['hidden']))
    net.load_state_dict(data['state_dict'])
    net.eval()
    if data.get('feature_names') is not None and list(data['feature_names']) != FEATURE_NAMES:
        raise ValueError(f'{path}: feature layout differs from quality.FEATURE_NAMES')
    return net


class CandidateTokens:
    """memory.candidate_tokens with quality.CloseFeatures for one env: (1, 9 x 7), per candidate its error e_i (3),
    q^S, q^D = Q(features with the candidate's offset), its place on the waist (x, z)."""

    def __init__(self, dt, path=QUALITY_FILE):
        self.dt = dt
        c = torch.tensor(M_CANDIDATES_MM) / 1000.0
        self.cand_x, self.cand_z = c[:, 0], c[:, 1]
        self.q_s = torch.tensor(M_QUALITY_S)
        self.k = len(M_CANDIDATES_MM)
        self.q = load_quality(path)
        self.reset()

    def reset(self):
        self.prev_tcp = torch.zeros(1, 3)
        self.tcp_v = torch.zeros(1, 3)
        self.first = True

    def _features(self, d, fut, base, yaw_sc, lag, aim_b):
        n = d.shape[0]
        e = d[:, :3]
        grid = fut[:, :3 * N_TAU].view(n, N_TAU, 3)
        has = fut[:, -1:] > 0.5
        grid = torch.where(has[:, :, None], grid, e[:, None].expand_as(grid))
        e = e + aim_b
        grid = grid + aim_b[:, None]
        return torch.cat([e, d[:, 6:9], d[:, 9:11], grid.flatten(1), has.float(), base, yaw_sc, self.tcp_v, lag], -1)

    @torch.no_grad()
    def step(self, d, fut, base, yaw_sc, tcp, tcp_target, d_student=None):
        """d (1, 13) drone estimate, fut (1, 85) predictor output, base (1, 14), yaw_sc (1, 2) (sin, cos of twice the
        gripper yaw error), tcp / tcp_target (1, 3) in the base frame; d_student: the student's view of the drone
        estimate (the same here) -> (1, 63)."""
        n, k = 1, self.k
        v = (tcp - self.prev_tcp) / self.dt
        self.tcp_v = torch.zeros_like(v) if self.first else v
        self.prev_tcp = tcp.clone()
        self.first = False
        ds = d if d_student is None else d_student
        psi = 0.5 * torch.atan2(ds[:, 11], ds[:, 12])
        off = torch.stack([self.cand_x[None] * torch.cos(psi)[:, None], self.cand_x[None] * torch.sin(psi)[:, None],
                           self.cand_z[None].expand(n, k)], dim=-1)
        lag = tcp_target - tcp
        feats = torch.stack([self._features(d, fut, base, yaw_sc, lag, off[:, i]) for i in range(k)], dim=1)
        q_d = self.q.prob(feats.reshape(n * k, -1)).view(n, k)
        e = ds[:, None, :3] + off
        tokens = torch.cat([e, self.q_s[None, :, None].expand(n, k, 1), q_d[..., None],
                            self.cand_x[None, :, None].expand(n, k, 1), self.cand_z[None, :, None].expand(n, k, 1)], -1)
        return tokens.flatten(1)


# ---------------------------------------------------------------------------------------------------------------
class History:
    """Isaac Lab CircularBuffer of one observation group with ``steps`` rows, oldest first: the first push after a
    reset fills every row."""

    def __init__(self, steps):
        self.steps = int(steps)
        self.buf = None

    def reset(self):
        self.buf = None

    def push(self, x):
        x = torch.as_tensor(x, dtype=torch.float32).reshape(1, -1)
        self.buf = x.expand(self.steps, -1).clone() if self.buf is None else torch.cat([self.buf[1:], x], dim=0)
        return self.buf


class ImageAug:
    """image_aug.wrist_rgbd_aug, ``mode="train"``, for one image: the per-episode draws of ``reset`` and the
    whole-image part of ``_augment`` (photometric, Gaussian pixel noise, 3 x 3 blur, depth noise ~ z^2, small holes,
    occluding rectangles), line by line. Not ported: the background replacement (RGB from a procedural bank, depth
    rendered / no return / plane outside the drone and the fingers): it randomizes the training scene, and the Gazebo
    scene is already another background. Isaac augments an episode with probability ``p_aug`` 0.8 in training; here
    ``p`` (default 1: every episode). ``reset(seed)`` makes the draws and the per-step noise of an episode reproducible
    (the same seed gives the same augmentation, e.g. for every input condition of a placement)."""

    MODES = ('off', 'train')

    def __init__(self, p=1.0):
        self.p_aug = float(p)
        self.g = None
        self.on = False

    def reset(self, seed):
        g = self.g = torch.Generator().manual_seed(10007 + int(seed))
        u = lambda lo, hi, *shape: lo + (hi - lo) * torch.rand(shape or (1,), generator=g)  # noqa: E731
        self.on = bool(torch.rand(1, generator=g) < self.p_aug)
        self.bright, self.contrast, self.sat = u(-0.2, 0.2), u(0.7, 1.3), u(0.6, 1.4)
        self.gamma = torch.exp(u(math.log(0.8), math.log(1.25)))
        self.gain = u(0.85, 1.15, 1, 3)
        self.noise = u(0.0, 0.03)
        self.blur = (torch.rand(1, generator=g) < 0.2).float()
        self.dnoise = u(0.0, 0.01)            # sigma = dnoise * z^2 [m]
        self.holes = u(0.0, 0.5)              # per-step probability of each of 3 small holes
        self.occ = u(0.0, 0.05)               # per-step probability of an occluding rectangle

    def params(self):
        """The episode's draws (for the log)."""
        if self.g is None:
            return None
        r = lambda t: [round(float(v), 4) for v in t.reshape(-1)]  # noqa: E731
        return {'on': self.on, 'p': self.p_aug, 'bright': r(self.bright), 'contrast': r(self.contrast),
                'saturation': r(self.sat), 'gamma': r(self.gamma), 'gain': r(self.gain), 'noise': r(self.noise),
                'blur': bool(self.blur[0] > 0), 'depth_noise': r(self.dnoise), 'holes': r(self.holes),
                'occluder': r(self.occ)}

    def __call__(self, rgb, depth):
        """rgb (1, 3, H, W) in [0, 1], depth (1, 1, H, W) [m] (inf: no return) -> augmented (rgb, depth)."""
        if not self.on:
            return rgb, depth
        g = self.g
        n, _, h, w = rgb.shape
        rgb_a, depth_a = rgb, depth
        # photometric (whole image)
        gray = rgb_a.mean(1, keepdim=True)
        x = gray + self.sat.view(-1, 1, 1, 1) * (rgb_a - gray)
        mean = x.mean(dim=(1, 2, 3), keepdim=True)
        x = mean + self.contrast.view(-1, 1, 1, 1) * (x - mean) + self.bright.view(-1, 1, 1, 1)
        x = x * self.gain.view(-1, 3, 1, 1)
        x = x.clamp(0, 1) ** self.gamma.view(-1, 1, 1, 1)
        xb = F.avg_pool2d(F.pad(x, (1, 1, 1, 1), mode='replicate'), 3, stride=1)
        x = torch.where(self.blur.view(-1, 1, 1, 1) > 0, xb, x)
        # randn_like with a generator: the noise follows the image's memory layout as in Isaac (RGB channels last)
        x = x + self.noise.view(-1, 1, 1, 1) * torch.empty_like(x).normal_(generator=g)
        # depth noise ~ z^2 and holes
        fin = torch.isfinite(depth_a)
        dn = depth_a + self.dnoise.view(-1, 1, 1, 1) * depth_a.clamp(max=10.0) ** 2 * torch.empty_like(
            depth_a).normal_(generator=g)
        depth_a = torch.where(fin, dn, depth_a)
        hole = torch.zeros(n, 1, h, w, dtype=torch.bool)
        yy = torch.arange(h).view(1, 1, h, 1)
        xx = torch.arange(w).view(1, 1, 1, w)
        for _ in range(3):
            act = (torch.rand(n, generator=g) < self.holes).view(-1, 1, 1, 1)
            cy, cx = torch.randint(0, h, (n, 1, 1, 1), generator=g), torch.randint(0, w, (n, 1, 1, 1), generator=g)
            ry, rx = torch.randint(1, 6, (n, 1, 1, 1), generator=g), torch.randint(1, 8, (n, 1, 1, 1), generator=g)
            hole |= act & ((yy - cy).abs() <= ry) & ((xx - cx).abs() <= rx)
        # occluding rectangle: random color, no depth return
        act = (torch.rand(n, generator=g) < self.occ).view(-1, 1, 1, 1)
        cy, cx = torch.randint(0, h, (n, 1, 1, 1), generator=g), torch.randint(0, w, (n, 1, 1, 1), generator=g)
        ry = (torch.rand((n, 1, 1, 1), generator=g) * 0.2 + 0.075) * h
        rx = (torch.rand((n, 1, 1, 1), generator=g) * 0.2 + 0.075) * w
        occ = act & ((yy - cy).abs() <= ry) & ((xx - cx).abs() <= rx)
        x = torch.where(occ, torch.rand((n, 3, 1, 1), generator=g).expand_as(x), x)
        depth_a = torch.where(hole | occ, torch.full_like(depth_a, math.inf), depth_a)
        return x.clamp(0, 1), depth_a


def rgbd_image(rgb, depth, depth_min=DEPTH_MIN, depth_max=DEPTH_MAX, aug=None):
    """student_obs.wrist_rgbd for one image: rgb (H, W, 3) uint8, depth (H, W) [m] along the optical axis (inf / nan
    where nothing is hit) -> (4, H, W) float32: RGB / 255, depth / depth_max (0 outside [depth_min, depth_max]).
    ``aug``: an :class:`ImageAug` applied before the depth encoding, as image_aug._clean does."""
    rgb = torch.as_tensor(np.ascontiguousarray(rgb)).float() / 255.0
    d = torch.as_tensor(np.ascontiguousarray(depth, dtype=np.float32))[..., None]
    if aug is not None and aug.on:
        r, dd = aug(rgb.permute(2, 0, 1)[None], d.permute(2, 0, 1)[None])
        rgb, d = r[0].permute(1, 2, 0), dd[0].permute(1, 2, 0)
    valid = torch.isfinite(d) & (d >= depth_min) & (d <= depth_max)
    d = torch.where(valid, d / depth_max, torch.zeros_like(d))
    return torch.cat([rgb, d], dim=-1).permute(2, 0, 1).contiguous()


# ---------------------------------------------------------------------------------------------------------------
POLICY_TERM = 'drone_grasp_rl.tasks.grasp_v2.mdp.student_obs:policy_term'
CLS_PART = {'drone_estimate': 'drone', 'base_measurement': 'base', 'predicted_future': 'future'}
IMAGE_FUNCS = ('drone_grasp_rl.tasks.grasp_v2.mdp.image_aug:wrist_rgbd_aug',
               'drone_grasp_rl.tasks.grasp_v2.mdp.student_obs:wrist_rgbd')


def _group_terms(group, term_funcs):
    """(name, part, start, stop, history) of an observation group of the run's env.yaml, checked."""
    skip = {'concatenate_terms', 'concatenate_dim', 'enable_corruption', 'history_length', 'flatten_history_dim',
            'history_order'}
    out = []
    for k, v in group.items():
        if k in skip or v is None or not isinstance(v, dict) or 'func' not in v:
            continue
        for key in ('noise', 'modifiers', 'clip', 'scale'):
            if v.get(key) is not None:
                raise ValueError(f'student input term {k}: {key} not supported ({v[key]})')
        if v.get('delay_max_lag', 0):
            raise ValueError(f'student input term {k}: observation delay not supported')
        prm = v.get('params') or {}
        if v['func'] == POLICY_TERM:
            part = CLS_PART.get(prm.get('cls_name'))
            if part is None:
                raise ValueError(f'student input term {k}: policy_term of {prm.get("cls_name")} not supported')
            out.append((k, part, prm.get('start', 0), prm.get('stop'), v.get('history_length') or 0))
        elif term_funcs.get(k) == v['func']:
            out.append((k, k, 0, None, v.get('history_length') or 0))
        else:
            raise ValueError(f'student input term {k} ({v["func"]}) is not supported by ocean_sim2sim_rl')
    return out


class StudentInputs:
    """The student's groups of one episode (those in ``shapes``: :func:`.student_policy.group_shapes`) from the run's
    env.yaml (``observations``) and the teacher parts of each step. The predictor runs only when its output is read
    (``student_future``, a ``future`` slot in ``student``, or the candidate tokens), the candidate tokens only for
    ``student_memory`` (tasks ``-Student`` keep both in the env, but candidates 9 and 7-R do not read them).

    ``term_funcs``: the teacher term functions ocean_sim2sim_rl knows (agent.TERM_FUNCS)."""

    def __init__(self, env_cfg, dt, stabilize, term_funcs, shapes):
        obs = env_cfg['observations']
        self.student_terms = _group_terms(obs['student'], term_funcs)
        self.history_terms = _group_terms(obs['student_history'], term_funcs)
        self.future_slice = None
        if 'student_future' in shapes:
            fut = _group_terms(obs['student_future'], term_funcs)
            if len(fut) != 1 or fut[0][1] != 'future':
                raise ValueError(f'student_future group {fut}: expected one predicted_future slice')
            self.future_slice = fut[0][2:4]
        # the candidate tokens read the predictor output too
        uses_future = (self.future_slice is not None or 'student_memory' in shapes
                       or any(p == 'future' for _, p, *_ in self.student_terms + self.history_terms))
        self.predictor = None
        if uses_future:
            pred = obs['predictor']['future']
            if pred['func'] != 'drone_grasp_rl.tasks.grasp_v2.mdp.future:predicted_future':
                raise ValueError(f'predictor {pred["func"]} not supported')
            self.predictor = BasePredictor(pred.get('params'), dt, stabilize)
        self.memory = None
        if 'student_memory' in shapes:
            mem = obs['student_memory']['tokens']
            if mem['func'] != 'drone_grasp_rl.tasks.grasp_v2.mdp.memory:candidate_tokens' or (mem.get('params') or {}):
                raise ValueError(f'student_memory {mem["func"]} {mem.get("params")} not supported')
            self.memory = CandidateTokens(dt)
        img = obs['student_image']['image']
        if img['func'] not in IMAGE_FUNCS:
            raise ValueError(f'student_image {img["func"]} not supported')
        steps = {h for *_, h in self.history_terms}
        if len(steps) != 1 or 0 in steps:
            raise ValueError(f'student_history terms {self.history_terms}: one common history length expected')
        self.history = History(steps.pop())
        self.shapes = shapes
        self.image_hw = tuple(shapes['student_image'][1:])
        self.future = None

    def reset(self, predictor_hist=None):
        if self.predictor is not None:
            self.predictor.reset(predictor_hist)
        if self.memory is not None:
            self.memory.reset()
        self.history.reset()
        self.future = None

    @staticmethod
    def _cat(parts, terms):
        return torch.cat([parts[p].float().reshape(1, -1)[:, a:b] for _, p, a, b, _ in terms], dim=-1)

    def step(self, parts, channels, image):
        """parts: the teacher's actor input parts of the step (agent.Agent.parts), channels (1, 6) base channels,
        image (4, H, W) -> {group: tensor without the batch dimension} for the groups in ``shapes``, the predictor
        output (None without a predictor) in ``self.future``."""
        img = torch.as_tensor(image, dtype=torch.float32)
        if tuple(img.shape) != tuple(self.shapes['student_image']):
            raise ValueError(f'student image {tuple(img.shape)}, the student takes {self.shapes["student_image"]}')
        fut = None
        if self.predictor is not None:
            fut = self.predictor.step(channels, parts['tcp_pos'], parts['drone'])
            parts = dict(parts, future=fut)
        out = {'student': self._cat(parts, self.student_terms)[0],
               'student_history': self.history.push(self._cat(parts, self.history_terms)),
               'student_image': img}
        if self.future_slice is not None:
            a, b = self.future_slice
            out['student_future'] = fut[0, a:b]
        if self.memory is not None:
            out['student_memory'] = self.memory.step(parts['drone'].float(), fut, parts['base'].float(),
                                                     parts['gripper_yaw'].float(), parts['tcp_pos'].float(),
                                                     parts['tcp_target'].float())[0]
        self.future = fut
        return {g: out[g] for g in self.shapes}
