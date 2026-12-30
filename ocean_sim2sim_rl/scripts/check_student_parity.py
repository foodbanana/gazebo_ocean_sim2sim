#!/usr/bin/env python3
"""Image student parity with drone_grasp_rl: replay a parity dump (``scripts/parity_dump_v2.py`` there) through
ocean_sim2sim_rl's student loader and compare.

  network   the recorded input groups the student reads -> StudentActor (recurrent state 0 at each episode start)
            -> actions, and the recurrent state after each step where the dump has it (``gru_h_out``: StudentModel /
            CnnGruModel GRU, any of the shapes (1, 64), (1, 1, 64); ``frame_buf_out`` / ``frame_valid_out``:
            FrameAttentionModel past frame tokens and their valid mask)

The inputs themselves (rebuilt from the recorded teacher columns and frames): scripts/check_student_inputs.py.

  python3 scripts/check_student_parity.py --checkpoint <run>/model_1499.pt --dump <run>/parity
"""
import argparse
import sys
from pathlib import Path

import numpy as np
import torch

from ocean_sim2sim_rl.student_policy import load_student


def main():
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    ap.add_argument('--checkpoint', required=True)
    ap.add_argument('--dump', required=True, help='folder with env<i>_ep<k>.npz')
    # dumps recorded with TF32 matmuls on the Isaac GPU (v2_rvii_augmd): about 1e-4 of the channel's size against
    # float32 on the CPU here (1e-4 x the TCP step 0.015 m = 1.5e-6 m); dumps from 12/30 on are plain float32 (Isaac's
    # own replay: 4e-6). The gripper close decision must not change
    ap.add_argument('--rtol', type=float, default=5e-4,
                    help="pass: |diff| <= rtol x the channel's largest |recorded action| in the episode")
    a = ap.parse_args()
    actor, env, _, _ = load_student(a.checkpoint)
    close_thr = float(env['actions']['gripper_action']['close_threshold'])
    files = sorted(Path(a.dump).expanduser().glob('env*_ep*.npz'))
    if not files:
        sys.exit(f'no env*_ep*.npz in {a.dump}')
    worst = 0.0
    for f in files:
        z = np.load(f)
        actor.reset()
        da, dh, dv = 0.0, None, 0
        acts = []
        for t in range(len(z['actions'])):
            act = actor.step({k: z[k][t] for k in actor.groups}).numpy()
            acts.append(act)
            da = max(da, float(np.abs(act - z['actions'][t]).max()))
            h, key = actor.hidden, None
            if isinstance(h, tuple):
                if 'frame_valid_out' in z:
                    dv += int((h[1].numpy().reshape(-1) != z['frame_valid_out'][t].reshape(-1)).sum())
                h, key = h[0], 'frame_buf_out'
            elif h is not None:
                key = 'gru_h_out'
            if key in z:
                dh = max(dh or 0.0, float(np.abs(h.numpy().reshape(-1) - z[key][t].reshape(-1)).max()))
        acts = np.array(acts)
        ratio = float((np.abs(acts - z['actions']).max(0) / (a.rtol * np.abs(z['actions']).max(0))).max())
        flips = int(((acts[:, 3] < close_thr) != (z['actions'][:, 3] < close_thr)).sum())
        worst = max(worst, ratio + (flips > 0 or dv > 0) * 1e9)
        print(f'{f.name}: {len(z["actions"])} steps, max |action diff| {da:.2e} ({ratio:.2f} of the tolerance), '
              f'gripper close decision changed {flips}x, max |recurrent state diff| '
              f'{"not in the dump" if dh is None else f"{dh:.2e}"}{f", frame valid mask differs {dv}x" if dv else ""}, '
              f'|action| max per channel {np.abs(z["actions"]).max(0).round(2).tolist()}')
    ok = worst <= 1.0
    print(f'network: {"PASS" if ok else "FAIL"} (worst {min(worst, 999):.2f} of rtol {a.rtol:g} x channel size)')
    sys.exit(0 if ok else 1)


if __name__ == '__main__':
    torch.set_num_threads(1)
    main()
