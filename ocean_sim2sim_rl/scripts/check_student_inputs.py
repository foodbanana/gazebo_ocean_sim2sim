#!/usr/bin/env python3
"""Image student inputs: ocean_sim2sim_rl's ports (student_inputs.py) against drone_grasp_rl.

  dump      drone_grasp_rl's parity dump (scripts/parity_dump_v2.py there): from the recorded teacher input columns
            (policy group) and the recorded predictor output, rebuild the groups the student reads (student,
            student_history, student_image from the raw renders, and for StudentModel runs student_future and
            student_memory with the quality network), and compare with the recorded groups
  predictor the predictor slot (BasePredictor) against drone_grasp_rl's own future.predicted_future, run here with
            stand-ins for the Isaac Lab managers, on the same synthetic base motion, TCP path and marker estimates
            (losses, ages): its history at an episode start comes from the simulation's motion command (warm start),
            which the dump does not have, so the dump cannot check it
  image_aug the optional image augmentation (ImageAug) against drone_grasp_rl's image_aug.wrist_rgbd_aug._augment
            (mode train) with the same per-episode draws, the same random numbers and the background kept (the keep
            mask everywhere), on the dump's raw renders

  python3 scripts/check_student_inputs.py --source <drone_grasp_rl checkout> --run <run folder with parity/>
"""
import argparse
import importlib.util
import inspect
import json
import math
import sys
import types
from pathlib import Path

import numpy as np
import torch

from ocean_sim2sim_rl import student_inputs as si
from ocean_sim2sim_rl.agent import TERM_FUNCS
from ocean_sim2sim_rl.policy import load_yaml
from ocean_sim2sim_rl.student_policy import group_shapes


def check_dump(run, tol):
    env = load_yaml(run / 'params' / 'env.yaml')
    agent = load_yaml(run / 'params' / 'agent.yaml')
    lay = json.loads((run / 'parity' / 'layout.json').read_text())
    dt = float(lay['step_dt'])
    cks = sorted(run.glob('model_*.pt'), key=lambda p: int(p.stem.split('_')[1]))
    if not cks:
        sys.exit(f'no model_*.pt in {run}')
    shapes = group_shapes(agent, torch.load(cks[-1], map_location='cpu', weights_only=False)['student_state_dict'])
    stab = bool(env['actions']['arm_action']['stabilize'])
    inp = si.StudentInputs(env, dt, stab, TERM_FUNCS, shapes)
    cols, i = {}, 0
    for t in lay['groups']['policy']:
        cols[t['term']] = slice(i, i + t['dim'][0])
        i += t['dim'][0]
    worst = {}
    files = sorted((run / 'parity').glob('env*_ep*.npz'))
    for f in files:
        z = np.load(f)
        if inp.memory is not None:
            inp.memory.reset()
        inp.history.reset()
        T = len(z['actions'])
        diffs = {k: 0.0 for k in inp.shapes}
        for t in range(T):
            pol = torch.as_tensor(z['policy'][t:t + 1])
            parts = {k: pol[:, s] for k, s in cols.items()}
            got = {}
            if inp.predictor is not None:
                fut = torch.as_tensor(z['predictor'][t:t + 1])
                parts['future'] = fut
                if inp.future_slice is not None:
                    a, b = inp.future_slice
                    got['student_future'] = fut[0, a:b]
                if inp.memory is not None:
                    got['student_memory'] = inp.memory.step(parts['drone'], fut, parts['base'], parts['gripper_yaw'],
                                                            parts['tcp_pos'], parts['tcp_target'])[0]
            got['student'] = inp._cat(parts, inp.student_terms)[0]
            got['student_history'] = inp.history.push(inp._cat(parts, inp.history_terms))
            for k, v in got.items():
                diffs[k] = max(diffs[k], float((v.numpy() - z[k][t]).__abs__().max()))
        for j, t in enumerate(z['raw_steps']):
            img = si.rgbd_image(z['raw_rgb'][j], z['raw_depth'][j]).numpy()
            diffs['student_image'] = max(diffs['student_image'], float(np.abs(img - z['student_image'][t]).max()))
        print(f'{f.name} ({T} steps, {len(z["raw_steps"])} raw images): '
              + ', '.join(f'{k} {v:.1e}' for k, v in diffs.items()))
        for k, v in diffs.items():
            worst[k] = max(worst.get(k, 0.0), v)
    ok = all(v <= tol for v in worst.values())
    print(f'dump: {"PASS" if ok else "FAIL"} (worst {max(worst.values()):.1e}, tol {tol:g})')
    return ok


# ---------------------------------------------------------------------------------------------------------------
def load_isaac_future(source):
    """drone_grasp_rl's mdp/future.py with stand-ins for what it imports from Isaac Lab and its package."""
    src = source / 'src' / 'drone_grasp_rl' / 'tasks' / 'grasp_v2' / 'mdp'
    cands = sorted(source.glob('.venv/lib/python3*/site-packages/isaaclab/utils/math.py'))
    if not cands:
        sys.exit(f'no Isaac Lab math module under {source}/.venv (needed for the predictor check)')

    def load(name, path):
        spec = importlib.util.spec_from_file_location(name, path)
        mod = importlib.util.module_from_spec(spec)
        sys.modules[name] = mod
        spec.loader.exec_module(mod)
        return mod

    if not hasattr(torch.jit, 'script'):        # removed in recent torch; the math module only decorates with it
        torch.jit.script = lambda fn: fn
    for name in ('isaaclab', 'isaaclab.utils'):
        sys.modules.setdefault(name, types.ModuleType(name))
    math_utils = load('isaaclab.utils.math', cands[0])
    sys.modules['isaaclab.utils'].math = math_utils
    sys.modules['isaaclab'].utils = sys.modules['isaaclab.utils']
    pkg = types.ModuleType('gp')
    pkg.__path__ = []
    sys.modules['gp'] = pkg
    load('gp.predictor', src / 'predictor.py')
    judge = types.ModuleType('gp.judge')
    judge.get_judge = None
    sys.modules['gp.judge'] = judge
    sensors = types.ModuleType('gp.sensors')

    class SteppedTerm:
        def __init__(self, cfg, env):
            self.cfg, self.num_envs, self.device = cfg, env.num_envs, env.device
            self.out = None
            sig = inspect.signature(self.__call__)
            self.p = {k: v.default for k, v in sig.parameters.items() if v.default is not inspect.Parameter.empty}
            self.p.update(cfg.params)

        def _fresh(self, env):
            return True

        def _invalidate(self):
            pass

        def _ids(self, env_ids):
            return torch.arange(self.num_envs) if env_ids is None else torch.as_tensor(env_ids)

    sensors._SteppedTerm = SteppedTerm
    sensors._sensor_term = lambda env, name: env.terms[name]
    sys.modules['gp.sensors'] = sensors
    text = (src / 'future.py').read_text()
    mod = types.ModuleType('gp.future')
    mod.__package__ = 'gp'
    sys.modules['gp.future'] = mod
    exec(compile(text, str(src / 'future.py'), 'exec'), mod.__dict__)
    return mod, math_utils


def check_predictor(source, steps, seed, tol):
    fut, mu = load_isaac_future(source)
    dt = 1.0 / 30.0
    ok = True
    for stabilize, model, l2, l2_imu in ((True, 'hold', False, True), (True, 'hold', True, True),
                                          (False, 'hold', False, True), (True, 'cv', False, True),
                                          (True, 'hold', True, False)):
        g = torch.Generator().manual_seed(seed)
        params = {'drone_view': 'student', 'drone_model': model}
        cfg = types.SimpleNamespace(params=params)
        b = types.SimpleNamespace(l2_imu=l2_imu)
        d = types.SimpleNamespace()
        arm = types.SimpleNamespace(cfg=types.SimpleNamespace(stabilize=stabilize))
        env = types.SimpleNamespace(num_envs=1, device='cpu', step_dt=dt, termination_manager=True,
                                    terms={'base': b, 'drone': d},
                                    action_manager=types.SimpleNamespace(get_term=lambda name: arm))
        iso = fut.predicted_future(cfg, env)
        mine = si.BasePredictor(params, dt, stabilize)
        L = mine.history_length
        tt = torch.arange(-L + 1, steps + 1) * dt
        amp = torch.tensor([0.05, 0.08, 0.15, 0.06, 0.04, 0.03])
        w = torch.tensor([0.9, 1.3, 1.1, 0.7, 1.7, 0.5])
        ph = torch.rand(6, generator=g) * 6.28
        motion = (amp[:, None] * torch.sin(w[:, None] * 2 * math.pi * 0.3 * tt[None] + ph[:, None])
                  + 0.002 * torch.randn(6, len(tt), generator=g))                # (6, L + steps)
        hist = motion[:, :L]
        mine.reset(hist)
        iso.ar.reset(torch.arange(6), hist[:, :-1].clone())
        iso.fill_now[:] = hist[:, -1]
        iso.need_fill[:] = False
        tcp = torch.tensor([[0.55, 0.0, 0.62]])
        worst, e_max, held = 0.0, 0.0, 0
        valid, age = False, 0.0
        for k in range(steps):
            x = motion[:, L + k - 1]
            if k == 0:
                x = hist[:, -1]
            q = mu.quat_from_euler_xyz(x[3:4], x[4:5], x[5:6])
            b.held = torch.cat([x[None, :3], q], dim=-1)
            b.q_ahrs = q
            b.l2 = torch.tensor([l2])
            b.l2_est = torch.stack([x[2], x[5]])[None]
            tcp = tcp + 0.004 * torch.randn(1, 3, generator=g)
            arm.tcp_pose_b = (lambda t=tcp: (t, None))
            if torch.rand(1, generator=g).item() < 0.15:
                valid = not valid
            age = min(age + dt, 1.0) if not valid else float(0.033 + 0.05 * torch.rand(1, generator=g).item())
            e = torch.tensor([[0.05, -0.02, 0.10]]) + 0.01 * torch.randn(1, 3, generator=g)
            est = torch.zeros(1, 13)
            est[:, :3], est[:, 9], est[:, 10] = e, float(valid), age
            d.out = d.out_student = est
            env.episode_length_buf = torch.tensor([k])
            ref = iso(env, **params)
            ch = si.base_channels(types.SimpleNamespace(held=b.held, q_ahrs=b.q_ahrs, l2=b.l2, l2_imu=l2_imu,
                                                        l2_est=b.l2_est, level='L2' if l2 else 'L1'))
            got = mine.step(ch, tcp, est)
            worst = max(worst, float((got - ref).abs().max()))
            e_max = max(e_max, float(ref[0, :48].abs().max()))
            held += int(ref[0, -1] > 0.5)
        name = f'stabilize {stabilize}, {model}, {"L2" if l2 else "L1"}{" l2_imu" if l2_imu else ""}'
        print(f'predictor ({name}): {steps} steps ({held} with a drone point), max |diff| {worst:.1e}, '
              f'|e(tau)| max {e_max:.3f} m')
        ok &= worst <= tol
    print(f'predictor: {"PASS" if ok else "FAIL"} (tol {tol:g})')
    return ok


def load_isaac_image_aug(source):
    """drone_grasp_rl's mdp/image_aug.py with stand-ins for its Isaac Lab and package imports."""
    src = source / 'src' / 'drone_grasp_rl' / 'tasks' / 'grasp_v2' / 'mdp'
    for name in ('isaaclab', 'isaaclab.managers', 'drone_grasp_rl', 'drone_grasp_rl.assets',
                 'drone_grasp_rl.assets.cameras'):
        sys.modules.setdefault(name, types.ModuleType(name))
    mgr = sys.modules['isaaclab.managers']
    mgr.ManagerTermBase = type('ManagerTermBase', (), {'__init__': lambda self, cfg, env: None})
    mgr.ObservationTermCfg = object
    sys.modules['drone_grasp_rl.assets.cameras'].D456 = types.SimpleNamespace(
        depth=types.SimpleNamespace(min_z=si.DEPTH_MIN))
    pkg = types.ModuleType('gpa')
    pkg.__path__ = []
    sys.modules['gpa'] = pkg
    so = types.ModuleType('gpa.student_obs')
    so.STUDENT_DEPTH_MAX = si.DEPTH_MAX
    sys.modules['gpa.student_obs'] = so
    mod = types.ModuleType('gpa.image_aug')
    mod.__package__ = 'gpa'
    sys.modules['gpa.image_aug'] = mod
    exec(compile((src / 'image_aug.py').read_text(), str(src / 'image_aug.py'), 'exec'), mod.__dict__)
    return mod


def check_image_aug(source, run, episodes=300):
    """ImageAug vs image_aug.wrist_rgbd_aug._augment: same draws (copied into the Isaac term), the same global random
    stream for the per-step noise, keep mask everywhere (= no background replacement)."""
    ia_mod = load_isaac_image_aug(source)
    frames = []
    for f in sorted((run / 'parity').glob('env*_ep*.npz')):
        z = np.load(f)
        frames += [(z['raw_rgb'][j], z['raw_depth'][j]) for j in range(0, len(z['raw_rgb']), 7)]
    worst, n_holes, n_occ, n_blur = 0.0, 0, 0, 0
    for k in range(episodes):
        rgb8, d = frames[k % len(frames)]
        rgb = torch.as_tensor(rgb8).float().permute(2, 0, 1)[None] / 255.0
        depth = torch.as_tensor(np.asarray(d, np.float32))[None, None]
        mine = si.ImageAug()
        mine.reset(k)
        if k % 3 == 0:                # exercise every branch often: blur, many holes, an occluder at each step
            mine.blur[:] = 1.0
            mine.holes[:] = 0.5
            mine.occ[:] = 1.0
        t = object.__new__(ia_mod.wrist_rgbd_aug)
        h, w = rgb.shape[2:]
        t.n, t.h, t.w, t.dev = 1, h, w, 'cpu'
        t.on = torch.tensor([True])
        t.bank = torch.zeros(1, 3, h, w)
        t.bg_idx = torch.zeros(1, dtype=torch.long)
        t.bg_flip = torch.zeros(1, 2, dtype=torch.bool)
        t.bg_shift = torch.zeros(1, 2, dtype=torch.long)
        t.depth_mode = torch.zeros(1, dtype=torch.long)          # background depth: the rendered one
        t.plane = torch.zeros(1, 3)
        for a in ('bright', 'contrast', 'sat', 'gamma', 'gain', 'noise', 'blur', 'dnoise', 'holes', 'occ'):
            setattr(t, a, getattr(mine, a).clone())
        t._keep_mask = lambda env, dd: torch.ones_like(dd, dtype=torch.bool)
        torch.manual_seed(k)
        ri, di = t._augment(None, rgb, depth)
        mine.g = None                 # the global stream, as the Isaac term
        torch.manual_seed(k)
        rm, dm = mine(rgb, depth)
        same_inf = torch.equal(torch.isinf(di), torch.isinf(dm))
        fin = torch.isfinite(di)
        err = max(float((ri - rm).abs().max()), float((di[fin] - dm[fin]).abs().max()) if bool(fin.any()) else 0.0)
        worst = max(worst, err if same_inf else math.inf)
        n_holes += int(torch.isinf(di).sum() > torch.isinf(depth).sum())
        n_occ += int(bool(mine.occ > 0.5))
        n_blur += int(bool(mine.blur > 0))
    ok = worst <= 1e-6
    print(f'image_aug: {"PASS" if ok else "FAIL"} ({episodes} images from the dump, max diff {worst:.1e}; with new '
          f'holes / occluders {n_holes}, forced occluder {n_occ}, blur {n_blur})')
    # per-episode draws: the Isaac term's own reset (n environments) against ImageAug.reset over as many seeds
    n = 4000
    env = types.SimpleNamespace(num_envs=n, device='cpu', scene={'wrist_cam': types.SimpleNamespace(
        cfg=types.SimpleNamespace(height=96, width=128))})
    t = ia_mod.wrist_rgbd_aug(types.SimpleNamespace(params={'mode': 'train', 'bank_size': 8, 'p_aug': 1.0}), env)
    torch.manual_seed(0)
    t.reset()
    draws = []
    for k in range(n):
        m = si.ImageAug()
        m.reset(k)
        draws.append(m)
    worst_d = 0.0
    for a in ('bright', 'contrast', 'sat', 'gamma', 'gain', 'noise', 'blur', 'dnoise', 'holes', 'occ'):
        x = getattr(t, a).float().reshape(-1)
        y = torch.cat([getattr(m, a).reshape(-1) for m in draws])
        span = float(max(x.max(), y.max()) - min(x.min(), y.min())) or 1.0
        d = max(abs(float(x.min() - y.min())), abs(float(x.max() - y.max())), abs(float(x.mean() - y.mean()))) / span
        worst_d = max(worst_d, d)
    ok_d = worst_d < 0.03 and all(m.on for m in draws[:50])
    print(f'image_aug draws: {"PASS" if ok_d else "FAIL"} ({n} episodes against the Isaac term\'s reset: min, max and '
          f'mean of every parameter within {worst_d:.3f} of its range)')
    return ok and ok_d


def main():
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    ap.add_argument('--source', required=True, help='drone_grasp_rl checkout (its .venv has Isaac Lab)')
    ap.add_argument('--run', required=True, help='run folder with params/ and parity/')
    ap.add_argument('--steps', type=int, default=300)
    ap.add_argument('--tol', type=float, default=1e-5)
    a = ap.parse_args()
    torch.set_num_threads(1)
    ok = check_dump(Path(a.run).expanduser().resolve(), a.tol)
    ok &= check_predictor(Path(a.source).expanduser().resolve(), a.steps, 0, a.tol)
    ok &= check_image_aug(Path(a.source).expanduser().resolve(), Path(a.run).expanduser().resolve())
    sys.exit(0 if ok else 1)


if __name__ == '__main__':
    main()
