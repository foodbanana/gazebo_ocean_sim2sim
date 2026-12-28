#!/usr/bin/env python3
"""Fit the PX4 response model of push_reference.py (drone_pushed reference) from free flight.

  # 1. scene with a moving PX4 setpoint, no policy: e.g. drone_motion:=follow follow_mode:=sweep_y, /sim/reset, then
  px4_track_fit.py record 40 sweep_y.npz        # /drone/px4/state: drone true position + setpoint, armed in air
  # (again with follow_mode sweep_x, and hold for the test)
  # 2. fit on the first half of each record, test on the second half (touch at many times, no push)
  px4_track_fit.py fit sweep_y.npz sweep_x.npz --test hold.npz

Prints the coefficients for push_reference.MODEL and the reference error within 1 s after a touch for the three
push_reference modes (model / contact / target). Isaac's hover reference: 16 mm mean, 42 mm p99 without contact.
"""

import argparse
import json
import time

import numpy as np

from ocean_sim2sim_rl import push_reference as pr

DT = pr.DT


def record(secs, out):
    import rclpy
    from std_msgs.msg import String
    rclpy.init()
    node = rclpy.create_node('px4_track_record')
    rows = []

    def cb(m):
        d = json.loads(m.data)
        if d.get('armed') and d.get('landed') == 'in_air' and d.get('true_position') and d.get('target'):
            rows.append([d['t'], *d['true_position'], *d['target']])
    node.create_subscription(String, '/drone/px4/state', cb, 50)
    t0 = time.time()
    while time.time() - t0 < secs:
        rclpy.spin_once(node, timeout_sec=0.1)
    a = np.array(rows)
    np.savez(out, a=a)
    e = np.linalg.norm(a[:, 1:4] - a[:, 4:7], axis=1)
    print(f'{out}: {len(a)} samples, {a[-1, 0] - a[0, 0]:.1f} s; |drone - setpoint| mean {e.mean():.3f} '
          f'p99 {np.percentile(e, 99):.3f} max {e.max():.3f} m')


def grid(a):
    t = a[:, 0]
    tt = np.arange(t[0], t[-1], DT)
    return (np.stack([np.interp(tt, t, a[:, 1 + i]) for i in range(3)], 1),
            np.stack([np.interp(tt, t, a[:, 4 + i]) for i in range(3)], 1))


def fit(records):
    """Least squares per axis with DC gain 1: x_k - u_{k-2} = a1 (x_{k-1} - u_{k-2}) + a2 (x_{k-2} - u_{k-2})
    + b0 (u_k - u_{k-2}) + b1 (u_{k-1} - u_{k-2}), b2 = 1 - a1 - a2 - b0 - b1."""
    model = {}
    for ax, name in enumerate('xy'):
        R, y = [], []
        for a in records:
            X, U = grid(a[:len(a) // 2])
            x, u = X[:, ax], U[:, ax]
            for k in range(2, len(x)):
                R.append([x[k - 1] - u[k - 2], x[k - 2] - u[k - 2], u[k] - u[k - 2], u[k - 1] - u[k - 2]])
                y.append(x[k] - u[k - 2])
        a1, a2, b0, b1 = np.linalg.lstsq(np.array(R), np.array(y), rcond=None)[0]
        model[name] = tuple(round(float(v), 4) for v in (a1, a2, b0, b1, 1 - a1 - a2 - b0 - b1))
    return model


def test(a, model, touch_window=1.0):
    """Episodes every 0.7 s in the second half, a touch 0.5 / 1.0 / 1.5 s in (no push): largest |drone - reference|
    within touch_window after it, per mode. The node's view: setpoints known up to now only."""
    t = a[:, 0]

    def sp_at(tq, ex, now):
        k = np.searchsorted(t, now, side='right')
        if k == 0:
            return None
        if tq > t[k - 1]:
            return a[k - 1, 4:7] if ex else None
        return np.array([np.interp(tq, t[:k], a[:k, 4 + i]) for i in range(3)])

    def drone(tq):
        return np.array([np.interp(tq, t, a[:, 1 + i]) for i in range(3)])
    res = {k: [] for k in pr.MODES}
    for t0 in np.arange(t[0] + (t[-1] - t[0]) / 2, t[-1] - 3, 0.7):
        for touch in (0.5, 1.0, 1.5):
            clock = {'now': t0}
            ref = pr.PushReference('model', lambda tq, ex: sp_at(tq, ex, clock['now']), t0, t_first=t[0],
                                   model=model)
            mx = dict.fromkeys(res, 0.0)
            for st in np.arange(0, touch + touch_window, 1 / 30):
                clock['now'] = t0 + st
                refs = ref.update(t0 + st, drone(t0 + st), st >= touch)
                if st >= touch:
                    for k in res:
                        mx[k] = max(mx[k], float(np.linalg.norm(drone(t0 + st) - refs[k])))
            for k in res:
                res[k].append(mx[k])
    return {k: (np.percentile(v, 99), max(v)) for k, v in res.items()}


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest='cmd', required=True)
    r = sub.add_parser('record')
    r.add_argument('seconds', type=float)
    r.add_argument('out')
    f = sub.add_parser('fit')
    f.add_argument('records', nargs='+')
    f.add_argument('--test', nargs='*', default=[], help='records used only for the test')
    a = ap.parse_args()
    if a.cmd == 'record':
        record(a.seconds, a.out)
        return
    recs = {p: np.load(p)['a'] for p in a.records}
    model = fit(list(recs.values()))
    print('MODEL =', json.dumps(model))
    for p, arr in {**recs, **{p: np.load(p)['a'] for p in a.test}}.items():
        res = test(arr, model)
        print(f'{p}: 1 s after a touch, p99 / max [mm]: '
              + ', '.join(f'{k} {v[0] * 1000:.0f} / {v[1] * 1000:.0f}' for k, v in res.items()))


if __name__ == '__main__':
    main()
