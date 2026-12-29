#!/usr/bin/env python3
"""Copy the pure-torch pieces of the drone_grasp_rl v2 policy code (the single source) into ocean_sim2sim_rl.

Only files without Isaac Lab imports are copied, byte for byte after a header that names the source:

  src/drone_grasp_rl/tasks/grasp_v2/kinematics.py  ->  ocean_sim2sim_rl/isaac_kinematics.py
      FK / Jacobian / damped least squares IK read from the URDF (drone_grasp_rl: "the real robot's policy loop on the
      laptop uses the same code, so the TCP target -> joint target step is identical")
  src/drone_grasp_rl/rl/models.py, rl/student_models.py  ->  ocean_sim2sim_rl/isaac_rl/ (same names: student_models
      imports .models)
      image student network (TokenAttentionModel, StudentModel; RSL-RL 5.5 + tensordict, no Isaac Lab)
  src/drone_grasp_rl/tasks/grasp_v2/mdp/predictor.py  ->  ocean_sim2sim_rl/isaac_rl/predictor.py
      online AR base predictor (pure torch) of the student's future inputs

The rest of the policy loop (measurement models, safety filter, judge) uses Isaac Lab tensors there and is ported by
hand in ocean_sim2sim_rl (each function names its source). Do not edit the copied files: when drone_grasp_rl changes
them, run this again and then check_rl_offline.

  python3 scripts/import_isaac_rl.py --source ~/isaaclab_ws/drone_grasp_rl
  python3 scripts/import_isaac_rl.py --source ~/isaaclab_ws/drone_grasp_rl --check   # only compare
"""
import argparse
import subprocess
import sys
from pathlib import Path

FILES = {'src/drone_grasp_rl/tasks/grasp_v2/kinematics.py': 'isaac_kinematics.py',
         'src/drone_grasp_rl/rl/models.py': 'isaac_rl/models.py',
         'src/drone_grasp_rl/rl/student_models.py': 'isaac_rl/student_models.py',
         'src/drone_grasp_rl/tasks/grasp_v2/mdp/predictor.py': 'isaac_rl/predictor.py'}
PKG_DIR = Path(__file__).resolve().parents[1] / 'ocean_sim2sim_rl'
MARK = '# --- copied file below, unchanged ---\n'


def git_info(path, rel):
    def run(*a):
        r = subprocess.run(['git', '-C', str(path), *a], capture_output=True, text=True)
        return r.stdout.strip() if r.returncode == 0 else ''
    commit = run('log', '-1', '--format=%h', '--', rel)
    if not commit:
        return 'not a git checkout'
    dirty = run('status', '--porcelain', '--', rel)
    return f'commit {commit}' + (' (uncommitted changes)' if dirty else '')


def header(rel, info):
    return (f'# Copied from drone_grasp_rl {rel} ({info}) by ocean_sim2sim_rl/scripts/import_isaac_rl.py.\n'
            '# Do not edit: run the script again when the source changes. License of the source: BSD-3-Clause\n'
            '# (drone_grasp_rl LICENSE, Copyright (c) 2026 foodbanana; the file keeps its own notice below).\n' + MARK)


def body(path):
    text = path.read_text()
    return text.split(MARK, 1)[1] if MARK in text else text


def main():
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    ap.add_argument('--source', required=True, help='drone_grasp_rl checkout')
    ap.add_argument('--check', action='store_true', help='only compare, exit 1 on a difference')
    a = ap.parse_args()
    src = Path(a.source).expanduser().resolve()
    bad = 0
    for rel, name in FILES.items():
        s, d = src / rel, PKG_DIR / name
        if not s.is_file():
            sys.exit(f'{s} missing (is --source a drone_grasp_rl checkout?)')
        same = d.is_file() and body(d) == s.read_text()
        if a.check:
            print(f'{name}: {"same as" if same else "DIFFERENT from"} {rel}')
            bad += not same
            continue
        d.parent.mkdir(exist_ok=True)
        d.write_text(header(rel, git_info(src, rel)) + s.read_text())
        print(f'{name} <- {rel} ({git_info(src, rel)})')
    sys.exit(1 if bad else 0)


if __name__ == '__main__':
    main()
