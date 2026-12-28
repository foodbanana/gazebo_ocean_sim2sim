"""Base motion from the boat IMU alone: the L2 base input as the real robot can compute it.

Only the IMU samples go in (time, gyro, specific force); no ground truth, no ROS, no Gazebo (numpy), so the same class
runs on the real robot. Per sample:

- attitude: a complementary filter with gyro bias estimation (Mahony): the gyro integrates the attitude, the
  accelerometer pulls the tilt towards its gravity direction with time constant 1 / ``kp`` (slow, so the wave
  accelerations average out), ``ki`` learns the gyro bias. Yaw is free (no heading reference); only roll / pitch are
  used.
- heave and yaw as a ship's motion reference unit computes them, the filter of drone_grasp_rl grasp_v2
  ``base_measurement`` (``l2_imu``, ``imu_hp_kernels``): a third-order high-pass ``s^3 / (s + w)^3``,
  ``w = 2 pi hp_hz``, of the double integral of the gravity-free vertical acceleration (heave) and of the integral of
  the yaw rate (yaw). Isaac runs it as a 32 s FIR at the policy rate on the true signal; here it runs as the exact
  IIR (cascaded first-order sections, exact for a piecewise constant input) at the IMU rate on the sensor signal.
  Constant biases give 0 once settled: after a start the outputs need about ``warmup`` s.
- the heave of the arm base, not of the IMU: the IMU sits ``r_b`` from the base, the tilt moves the base by
  ``(R r)_z`` relative to it (same high-pass).

Frames: ``R_bi`` = IMU axes in the arm base frame, ``r_b`` = arm base origin minus IMU origin, in the arm base frame.
Outputs are in the arm base frame (``gravity_b``, ``gyro_b``), heave [m] along the vertical, yaw [rad] about it.
"""

import math

import numpy as np

GRAVITY = 9.80665


def _skew(v):
    return np.array([[0.0, -v[2], v[1]], [v[2], 0.0, -v[0]], [-v[1], v[0], 0.0]])


def _exp_so3(phi):
    a = float(np.linalg.norm(phi))
    if a < 1e-12:
        return np.eye(3) + _skew(phi)
    k = _skew(phi / a)
    return np.eye(3) + math.sin(a) * k + (1.0 - math.cos(a)) * k @ k


def _orthonormal(R):
    u, _, vt = np.linalg.svd(R)
    return u @ vt


def roll_pitch(R):
    """Roll, pitch of the Z-Y-X angles (R = Rz Ry Rx; Isaac euler_xyz_from_quat) [rad]."""
    return math.atan2(R[2, 1], R[2, 2]), math.asin(max(-1.0, min(1.0, -R[2, 0])))


class _Lowpass:
    """w / (s + w), exact for an input held over the sample interval; starts at its first input."""

    def __init__(self, w):
        self.w, self.y = w, None

    def __call__(self, u, dt):
        if self.y is None:
            self.y = u
        else:
            self.y = self.y + (1.0 - math.exp(-self.w * dt)) * (u - self.y)
        return self.y


class _Highpass:
    """s / (s + w) = 1 - w / (s + w)."""

    def __init__(self, w):
        self.lp = _Lowpass(w)

    def __call__(self, u, dt):
        return u - self.lp(u, dt)


class ImuBaseEstimator:
    """L2 base input from the IMU samples (see the module doc). Feed every sample in time order with :meth:`update`,
    read :meth:`output` at a policy step."""

    def __init__(self, hp_hz=0.05, kp=0.5, ki=0.0625, R_bi=None, r_b=(0.0, 0.0, 0.0), warmup=40.0, max_gap=0.1):
        self.w = 2.0 * math.pi * hp_hz
        self.kp, self.ki = kp, ki
        self.R_bi = np.eye(3) if R_bi is None else np.asarray(R_bi, dtype=np.float64)
        self.r_i = self.R_bi.T @ np.asarray(r_b, dtype=np.float64)    # arm base origin from the IMU, IMU axes
        self.warmup, self.max_gap = warmup, max_gap
        w = self.w
        self._heave = [_Lowpass(w), _Lowpass(w), _Highpass(w)]       # s / (s + w)^3 = L L (1 - L) / w^2
        self._yaw = [_Lowpass(w), _Highpass(w), _Highpass(w)]        # s^2 / (s + w)^3 = L (1 - L) (1 - L) / w
        self._lever = [_Highpass(w), _Highpass(w), _Highpass(w)]     # s^3 / (s + w)^3
        self.R = None                # IMU attitude: IMU axes in a level frame (yaw arbitrary)
        self.bias = np.zeros(3)      # gyro bias estimate [rad/s] (subtracted for the attitude only)
        self.t = self.t0 = None
        self.gyro = np.zeros(3)
        self.heave = self.yaw = 0.0
        self.samples = self.gaps = 0

    @property
    def ready(self):
        return self.t is not None and self.t - self.t0 >= self.warmup

    def update(self, t, gyro, accel):
        """One IMU sample: time [s], angular velocity [rad/s] and specific force [m/s^2] (at rest +g up) in the IMU
        frame. Samples not newer than the last one are ignored."""
        gyro = np.asarray(gyro, dtype=np.float64)
        accel = np.asarray(accel, dtype=np.float64)
        if self.R is None:
            self._start(t, gyro, accel)
            return
        dt = t - self.t
        if dt <= 0.0:
            return
        if dt > self.max_gap:        # a hole in the stream: integrate over a nominal step only
            self.gaps += 1
            dt = self.max_gap
        self.t = t
        self.samples += 1
        self.gyro = gyro
        # attitude (Mahony): measured up direction vs the estimate's
        n = float(np.linalg.norm(accel))
        e = np.cross(accel / n, self.R.T @ np.array([0.0, 0.0, 1.0])) if n > 1e-6 else np.zeros(3)
        self.bias -= self.ki * e * dt
        self.R = _orthonormal(self.R @ _exp_so3((gyro - self.bias + self.kp * e) * dt))
        # heave of the IMU from the vertical acceleration, plus the tilt-driven offset of the arm base
        a_v = float(self.R[2] @ accel) - GRAVITY
        h = a_v / self.w ** 2
        for f in self._heave:
            h = f(h, dt)
        z = float(self.R[2] @ self.r_i)
        for f in self._lever:
            z = f(z, dt)
        self.heave = h + z
        # yaw from the yaw rate (Z-Y-X angle rate of the arm base)
        rb, pb = roll_pitch(self.R @ self.R_bi.T)
        w_b = self.R_bi @ gyro
        rate = (math.sin(rb) * w_b[1] + math.cos(rb) * w_b[2]) / max(math.cos(pb), 1e-3)
        y = rate / self.w
        for f in self._yaw:
            y = f(y, dt)
        self.yaw = y

    def _start(self, t, gyro, accel):
        """First sample: tilt from the accelerometer, yaw 0."""
        n = float(np.linalg.norm(accel))
        up = accel / n if n > 1e-6 else np.array([0.0, 0.0, 1.0])
        roll, pitch = math.atan2(up[1], up[2]), math.atan2(-up[0], math.hypot(up[1], up[2]))
        cr, sr, cp, sp = math.cos(roll), math.sin(roll), math.cos(pitch), math.sin(pitch)
        self.R = np.array([[1.0, 0.0, 0.0], [0.0, cr, -sr], [0.0, sr, cr]])
        self.R = np.array([[cp, 0.0, sp], [0.0, 1.0, 0.0], [-sp, 0.0, cp]]) @ self.R
        self.t = self.t0 = t
        self.gyro = gyro
        self.samples = 1

    def attitude_b(self):
        """Arm base attitude in the level frame (3, 3) (yaw arbitrary)."""
        return self.R @ self.R_bi.T

    def output(self):
        """dict: gravity_b (3) unit gravity direction in the arm base frame, roll / pitch [rad], heave [m], yaw [rad],
        gyro_b (3) latest angular velocity in the arm base frame [rad/s], ready, t [s]."""
        R = self.attitude_b()
        roll, pitch = roll_pitch(R)
        return {'gravity_b': R.T @ np.array([0.0, 0.0, -1.0]), 'roll': roll, 'pitch': pitch, 'heave': self.heave,
                'yaw': self.yaw, 'gyro_b': self.R_bi @ self.gyro, 'ready': self.ready, 't': self.t}


def fixed_transform(urdf_text, parent, child):
    """Pose of ``child`` in ``parent`` (R (3, 3), p (3)) through the URDF joint origins (joint positions 0): both
    links must hang off a common ancestor."""
    import xml.etree.ElementTree as ET
    root = ET.fromstring(urdf_text)
    up = {}
    for j in root.findall('joint'):
        o = j.find('origin')
        xyz = [float(v) for v in (o.get('xyz', '0 0 0') if o is not None else '0 0 0').split()]
        rpy = [float(v) for v in (o.get('rpy', '0 0 0') if o is not None else '0 0 0').split()]
        up[j.find('child').get('link')] = (j.find('parent').get('link'), _pose(xyz, rpy))

    def to_root(link):
        T, chain = np.eye(4), [link]
        while link in up:
            link, Tj = up[link]
            T = Tj @ T
            chain.append(link)
        return T, chain

    Tp, cp = to_root(parent)
    Tc, cc = to_root(child)
    if cp[-1] != cc[-1]:
        raise ValueError(f'{parent} and {child} are not in one tree')
    T = np.linalg.inv(Tp) @ Tc
    return T[:3, :3], T[:3, 3]


def _pose(xyz, rpy):
    r, p, y = rpy
    cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(y), math.sin(y)
    T = np.eye(4)
    T[:3, :3] = np.array([[cy, -sy, 0], [sy, cy, 0], [0, 0, 1]]) @ np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]]) \
        @ np.array([[1, 0, 0], [0, cr, -sr], [0, sr, cr]])
    T[:3, 3] = xyz
    return T
