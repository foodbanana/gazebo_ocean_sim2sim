#!/usr/bin/env python3
"""Base input error against the ground truth, per condition, from rl_policy_node episode logs.

Reads ``episode_*.pt`` in the given log directories (rl_policy_node ``log_dir``; logs need the ``rest`` frame, saved
since the evaluation matrix). For every policy step after the first (the measurement's first step is zero, as in
Isaac), it rebuilds the true base pose in the episode's rest frame from the logged arm base pose and compares the
base input (14 values: gravity in the base frame, yaw from the rest pose, position from the rest pose, its velocity,
angular velocity, mode):

- gravity direction error [deg], yaw error [deg]
- x / y position error [mm] (L1 levels; the L2 levels have heave only)
- heave error [mm], vertical velocity error [mm/s] (truth: finite difference over the policy step)
- true heave [mm] (how much the base moved)

L1_truth gives 0 everywhere (check of the rebuild). Usage:

    python3 scripts/base_input_error.py <log_dir> [<log_dir> ...]
"""
import collections
import glob
import math
import sys

import numpy as np
import torch

SIZES = {'arm_joint_pos': 6, 'arm_joint_vel': 6, 'gripper_pos': 1, 'gripper_closing': 1, 'tcp_pos': 3,
         'tcp_target': 3, 'drone': 13, 'base': 14, 'actions': 4, 'phase': 3, 'gripper_yaw': 2}
KEYS = ['g_deg', 'yaw_deg', 'pos_xy_mm', 'heave_mm', 'vz_mm_s', 'heave_true_mm']


def qmat(q):
    """Rotation matrix of an xyzw quaternion."""
    x, y, z, w = q
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def collect(dirs):
    agg = collections.defaultdict(lambda: collections.defaultdict(list))
    skipped = 0
    for d in dirs:
        for f in sorted(glob.glob(f'{d}/episode_*.pt')):
            D = torch.load(f, weights_only=False)
            if 'rest' not in D:
                skipped += 1
                continue
            r = D['result']
            cond = f'{r["base_level"]}:{r["drone_source"]}'
            i, sl = 0, {}
            for t in D['terms']:
                sl[t] = slice(i, i + SIZES[t])
                i += SIZES[t]
            rp, ry = np.array(D['rest']['pos']), D['rest']['yaw']
            Rr = qmat([0, 0, math.sin(ry / 2), math.cos(ry / 2)])
            a = agg[cond]
            prev = None
            for row in D['log'][1:]:
                b = np.array(row['obs'][sl['base']])
                R = qmat(row['base_quat'])
                p = Rr.T @ (np.array(row['base_pos']) - rp)
                g = R.T @ np.array([0, 0, -1.0])
                yaw = math.atan2((Rr.T @ R)[1, 0], (Rr.T @ R)[0, 0])
                a['g_deg'].append(math.degrees(math.acos(np.clip(np.dot(g, b[0:3]) / np.linalg.norm(b[0:3]), -1, 1))))
                a['yaw_deg'].append(abs(math.degrees(wrap(b[3] - yaw))))
                if not r['base_level'].startswith('L2'):
                    a['pos_xy_mm'].append(1000 * np.linalg.norm(b[4:6] - p[:2]))
                a['heave_mm'].append(1000 * abs(b[6] - p[2]))
                if prev is not None:
                    v = (p - prev[1]) / (row['t'] - prev[0])
                    a['vz_mm_s'].append(1000 * abs(b[9] - v[2]))
                a['heave_true_mm'].append(1000 * abs(p[2]))
                prev = (row['t'], p)
            a['success'].append(r['success'])
    return agg, skipped


def main():
    if len(sys.argv) < 2:
        sys.exit(__doc__)
    agg, skipped = collect(sys.argv[1:])
    print(f'{"condition":<16} {"success":>8} ' + ' '.join(f'{k + " rms / max":>24}' for k in KEYS))
    for c, a in agg.items():
        cells = []
        for k in KEYS:
            x = np.array(a[k])
            cells.append(f'{np.sqrt(np.mean(x ** 2)):9.2f} / {x.max():<9.2f}' if len(x) else '-')
        print(f'{c:<16} {sum(a["success"]):>3}/{len(a["success"]):<4} ' + ' '.join(f'{v:>24}' for v in cells))
    if skipped:
        print(f'({skipped} logs without the rest frame skipped)')


if __name__ == '__main__':
    main()
