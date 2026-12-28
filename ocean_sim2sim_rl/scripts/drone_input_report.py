#!/usr/bin/env python3
"""Drone input against the ground truth, from rl_policy_node episode logs (drone_source model or aruco).

Two tables:

1. Per wrist image (ArUco, every episode; with the model source the detector runs alongside): by the true depth of
   the marker along the optical axis, before the gripper closes: images, Isaac's view test passed (the visibility the
   t9-style model assumes), ArUco detected, and the e^B error of the detections at their capture time [mm].
2. Per policy step, before the close, per condition: the e^B error of the actor's drone input against the true e^B
   of that step [mm] (delay, noise, holding the last value after a loss all count), from the first valid
   measurement on (before it the estimate is zero), split into steps with a fresh measurement (valid 1) and held
   ones, and the share of held steps.

    python3 scripts/drone_input_report.py <log_dir> [<log_dir> ...]
"""
import collections
import glob
import sys

import numpy as np
import torch

SIZES = {'arm_joint_pos': 6, 'arm_joint_vel': 6, 'gripper_pos': 1, 'gripper_closing': 1, 'tcp_pos': 3,
         'tcp_target': 3, 'drone': 13, 'base': 14, 'actions': 4, 'phase': 3, 'gripper_yaw': 2}
DEPTH_BINS = [0.0, 0.10, 0.13, 0.17, 0.22, 0.30, 1.0]


def pct(x, q):
    return float(np.percentile(x, q)) if len(x) else float('nan')


def main():
    if len(sys.argv) < 2:
        sys.exit(__doc__)
    img = collections.defaultdict(lambda: {'n': 0, 'seen': 0, 'det': 0, 'err': []})
    step = collections.defaultdict(lambda: {'fresh': [], 'held': []})
    for d in sys.argv[1:]:
        for f in sorted(glob.glob(f'{d}/episode_*.pt')):
            D = torch.load(f, weights_only=False)
            r = D['result']
            t_close = r['judge']['t_close'] or r['duration_s']
            t0 = None
            for row in D['log'][:1]:
                t0 = row['t']
            ims = D.get('images') or []
            if ims:
                start = ims[0]['t']
                for im in ims:
                    if im['t'] - start > t_close or 'true_depth' not in im:
                        continue
                    b = np.digitize(im['true_depth'], DEPTH_BINS) - 1
                    c = img[b]
                    c['n'] += 1
                    c['seen'] += bool(im.get('isaac_seen'))
                    if im['detected']:
                        c['det'] += 1
                        c['err'].append(1000 * np.linalg.norm(np.subtract(im['e_b'], im['true_e_b'])))
            if 'drone_truth' not in D['log'][0]:
                continue
            i, sl = 0, {}
            for t in D['terms']:
                sl[t] = slice(i, i + SIZES[t])
                i += SIZES[t]
            cond = f'{r["base_level"]}:{r["drone_source"]}'
            started = False
            for row in D['log'][1:]:
                if row['t'] - t0 > t_close:
                    break
                o = row['obs'][sl['drone']]
                started = started or o[9] > 0.5
                if not started:
                    continue
                e = 1000 * np.linalg.norm(np.subtract(o[0:3], row['drone_truth'][0:3]))
                step[cond]['fresh' if o[9] > 0.5 else 'held'].append(e)
    print('1. wrist images before the close, by the true marker depth')
    print(f'{"depth [m]":<12} {"images":>7} {"Isaac view":>11} {"ArUco det":>10} {"err median":>11} {"p90":>7} {"max":>7}')
    for b in sorted(img):
        c = img[b]
        lo, hi = DEPTH_BINS[b], DEPTH_BINS[b + 1]
        print(f'{lo:.2f}-{hi:.2f}    {c["n"]:>7} {100 * c["seen"] / c["n"]:>10.0f}% {100 * c["det"] / c["n"]:>9.0f}% '
              f'{pct(c["err"], 50):>11.1f} {pct(c["err"], 90):>7.1f} {max(c["err"], default=float("nan")):>7.1f}')
    print('\n2. actor drone input e^B error per policy step before the close [mm]')
    print(f'{"condition":<16} {"steps":>6} {"held":>6} {"fresh median":>13} {"fresh p90":>10} {"held median":>12} '
          f'{"held p90":>9} {"all p90":>8}')
    for c, v in sorted(step.items()):
        a = v['fresh'] + v['held']
        print(f'{c:<16} {len(a):>6} {100 * len(v["held"]) / max(len(a), 1):>5.0f}% {pct(v["fresh"], 50):>13.1f} '
              f'{pct(v["fresh"], 90):>10.1f} {pct(v["held"], 50):>12.1f} {pct(v["held"], 90):>9.1f} {pct(a, 90):>8.1f}')


if __name__ == '__main__':
    main()
