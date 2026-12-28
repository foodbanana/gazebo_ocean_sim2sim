#!/usr/bin/env python3
"""IMU base estimate (ocean_sim2sim_rl.base_imu, base levels L2_imu / L2_deploy) against the Gazebo ground truth.

Runs the estimator on /base/imu for ``--seconds`` of sim time and compares it with the arm base (``link0``) pose from
/sim/boat_ground_truth (launch ground_truth:=true), after ``--skip`` s of settling:

- heave [mm]: the estimate against the true heave of the base (its height minus the mean height), and against the
  ideal motion reference unit (the same third-order high-pass on the true height: what a perfect IMU would give)
- yaw [deg]: the same, for the yaw about the vertical
- roll / pitch [deg] of the complementary filter (L2_deploy's tilt) against the truth, and the gravity direction
  error [deg]; for comparison, the Isaac AHRS model (L2, L2_imu) has 0.2 deg turn-on bias, 0.2 deg drift (100 s) and
  0.05 deg white noise per tilt axis

Usage (a sim running, nothing else needed):

    python3 scripts/base_imu_check.py [--seconds 240] [--skip 60] [--kp 0.5] [--ki 0.0625]
"""
import argparse
import math
import sys
from collections import deque

import numpy as np
import rclpy
from nav_msgs.msg import Odometry
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.utilities import remove_ros_args
from sensor_msgs.msg import Imu
from std_msgs.msg import String

from ocean_sim2sim_rl.base_imu import ImuBaseEstimator, _Highpass, fixed_transform, roll_pitch

NS = 1_000_000_000


def qmat(q):
    x, y, z, w = q
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--seconds', type=float, default=240.0, help='sim time to record [s]')
    ap.add_argument('--skip', type=float, default=60.0, help='settling time left out of the statistics [s]')
    ap.add_argument('--kp', type=float, default=0.5)
    ap.add_argument('--ki', type=float, default=0.0625)
    ap.add_argument('--hp-hz', type=float, default=0.05)
    ap.add_argument('--imu-topic', default='/base/imu')
    ap.add_argument('--imu-link', default='wamv/imu_wamv_link')
    ap.add_argument('--boat-link', default='wamv/base_link')
    ap.add_argument('--base-link', default='link0')
    a = ap.parse_args(remove_ros_args(sys.argv)[1:])

    rclpy.init()
    node = rclpy.create_node('base_imu_check')
    node.set_parameters([rclpy.parameter.Parameter('use_sim_time', value=True)])
    st = {'urdf': None, 'est': None, 'T': None, 'gt': deque(maxlen=400), 'rows': [], 't0': None}

    def on_urdf(m):
        if st['urdf'] is not None:
            return
        st['urdf'] = m.data
        R_bi, p_bi = fixed_transform(m.data, a.base_link, a.imu_link)
        st['est'] = ImuBaseEstimator(hp_hz=a.hp_hz, kp=a.kp, ki=a.ki, R_bi=R_bi, r_b=-p_bi)
        st['T'] = fixed_transform(m.data, a.boat_link, a.base_link)
        w = st['est'].w
        st['hp'] = {'z': [_Highpass(w) for _ in range(3)], 'yaw': [_Highpass(w) for _ in range(3)]}
        print(f'IMU at {np.round(p_bi, 3).tolist()} in {a.base_link}; recording {a.seconds:.0f} s', flush=True)

    def on_gt(m):
        s = m.header.stamp
        p, q = m.pose.pose.position, m.pose.pose.orientation
        st['gt'].append((s.sec * NS + s.nanosec, np.array([p.x, p.y, p.z]), qmat([q.x, q.y, q.z, q.w])))

    def truth_at(ns):
        best = min(st['gt'], key=lambda r: abs(r[0] - ns)) if st['gt'] else None
        if best is None or abs(best[0] - ns) > 0.006 * NS:
            return None
        Rt, pt = st['T']
        return best[1] + best[2] @ pt, best[2] @ Rt

    state = {'yaw_prev': None, 'yaw_unwrapped': 0.0, 't_prev': None}

    def on_imu(m):
        est = st['est']
        if est is None:
            return
        s = m.header.stamp
        ns = s.sec * NS + s.nanosec
        w, acc = m.angular_velocity, m.linear_acceleration
        est.update(ns / NS, (w.x, w.y, w.z), (acc.x, acc.y, acc.z))
        tr = truth_at(ns)
        if tr is None or state['t_prev'] == ns:
            return
        p, R = tr
        dt = 0.01 if state['t_prev'] is None else (ns - state['t_prev']) / NS
        state['t_prev'] = ns
        yaw = math.atan2(R[1, 0], R[0, 0])
        if state['yaw_prev'] is not None:
            state['yaw_unwrapped'] += math.atan2(math.sin(yaw - state['yaw_prev']), math.cos(yaw - state['yaw_prev']))
        state['yaw_prev'] = yaw
        z_hp, y_hp = p[2], state['yaw_unwrapped']
        for f in st['hp']['z']:
            z_hp = f(z_hp, dt)
        for f in st['hp']['yaw']:
            y_hp = f(y_hp, dt)
        o = est.output()
        roll, pitch = roll_pitch(R)
        g_true = R.T @ np.array([0.0, 0.0, -1.0])
        if st['t0'] is None:
            st['t0'] = ns
        st['rows'].append(((ns - st['t0']) / NS, p[2], z_hp, o['heave'], state['yaw_unwrapped'], y_hp, o['yaw'],
                           roll, pitch, o['roll'], o['pitch'],
                           math.acos(float(np.clip(np.dot(g_true, o['gravity_b']), -1.0, 1.0)))))

    latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)
    node.create_subscription(String, '/robot_description', on_urdf, latched)
    node.create_subscription(Odometry, '/sim/boat_ground_truth', on_gt, 200)
    node.create_subscription(Imu, a.imu_topic, on_imu, 200)
    try:
        while rclpy.ok() and (not st['rows'] or st['rows'][-1][0] < a.seconds):
            rclpy.spin_once(node, timeout_sec=0.5)
    except KeyboardInterrupt:
        pass
    rows = np.array([r for r in st['rows'] if r[0] >= a.skip])
    node.destroy_node()
    rclpy.shutdown()
    if len(rows) < 100:
        sys.exit(f'too few samples after the settling time ({len(rows)}); is the sim running with ground_truth:=true?')
    t, z, z_hp, h, yw, yw_hp, y_est, r, pch, r_est, p_est, g_err = rows.T
    heave = z - z.mean()
    yaw = yw - yw.mean()

    def rms(x):
        return float(np.sqrt(np.mean(np.square(x))))

    print(f'{t[-1] - t[0]:.0f} s after {a.skip:.0f} s settling, {len(rows)} IMU samples (kp {a.kp}, ki {a.ki}, '
          f'high-pass {a.hp_hz} Hz)')
    print(f'heave  true {1000 * rms(heave):6.1f} mm rms | estimate - true {1000 * rms(h - heave):6.1f} mm rms '
          f'(max {1000 * np.abs(h - heave).max():.1f}) | estimate - ideal high-pass {1000 * rms(h - z_hp):5.1f} mm rms '
          f'| ideal high-pass - true {1000 * rms(z_hp - heave):5.1f} mm rms')
    print(f'yaw    true {math.degrees(rms(yaw)):6.3f} deg rms | estimate - true {math.degrees(rms(y_est - yaw)):6.3f} '
          f'deg rms | estimate - ideal high-pass {math.degrees(rms(y_est - yw_hp)):6.3f} deg rms')
    print(f'tilt   true roll / pitch {math.degrees(rms(r - r.mean())):.3f} / {math.degrees(rms(pch - pch.mean())):.3f} '
          f'deg rms about their means | filter error roll {math.degrees(rms(r_est - r)):.3f} (max '
          f'{math.degrees(np.abs(r_est - r).max()):.3f}), pitch {math.degrees(rms(p_est - pch)):.3f} (max '
          f'{math.degrees(np.abs(p_est - pch).max()):.3f}) deg; gravity direction {math.degrees(rms(g_err)):.3f} deg '
          f'rms (max {math.degrees(g_err.max()):.3f})')


if __name__ == '__main__':
    main()
