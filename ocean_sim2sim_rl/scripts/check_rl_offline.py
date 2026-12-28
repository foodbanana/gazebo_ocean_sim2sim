#!/usr/bin/env python3
"""Offline parity check of ocean_sim2sim_rl against drone_grasp_rl (no Gazebo, no ROS).

1. the copied kinematics file is unchanged (scripts/import_isaac_rl.py --check)
2. the Gazebo robot description (xacro) has the same arm kinematics as the Isaac URDF of the run: TCP, gripper body
   and wrist camera poses at random joint values
3. actor: this package's Actor vs RSL-RL's MLPModel on random inputs
4. whole episodes on a synthetic world (ocean_sim2sim_rl/offline_scenario.py: moving base, hovering drone, arm that
   follows its commands): actor input term by term, actions, joint commands, judge phase and end reason, this
   package vs the drone_grasp_rl classes themselves (scripts/isaac_reference.py with drone_grasp_rl's Python).
   Measurement noise off (delays on), so both sides must agree to float precision.

  ~/vrx_ws/.venv/bin/python scripts/check_rl_offline.py --source ~/isaaclab_ws/drone_grasp_rl \
      --checkpoint <run>/model_<n>.pt
"""
import argparse
import json
import subprocess
import sys
import tempfile
from pathlib import Path

import torch

PKG = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(PKG))
from ocean_sim2sim_rl import measure, offline_scenario as sc  # noqa: E402
from ocean_sim2sim_rl.agent import Agent, State, TERMS  # noqa: E402
from ocean_sim2sim_rl.isaac_kinematics import SerialArmKinematics  # noqa: E402
from ocean_sim2sim_rl.policy import Checkpoint  # noqa: E402

REPO = PKG.parent
RB10_XACRO = REPO / 'rb10_1300e_rh_p12_description' / 'urdf' / 'rb10_1300e_rh_p12_d456.urdf.xacro'
ZERO_IMU = {'gyro': dict(mean=0.0, stddev=0.0, bias_mean=0.0, bias_stddev=0.0, dynamic_bias_stddev=0.0,
                         dynamic_bias_correlation_time=400.0, precision=0.0),
            'accel': dict(mean=0.0, stddev=0.0, bias_mean=0.0, bias_stddev=0.0, dynamic_bias_stddev=0.0,
                          dynamic_bias_correlation_time=175.0, precision=0.0)}
NOISE_FREE_DRONE = dict(delay=(0.05, 0.05), noise_scale=(1.0, 1.0), sigma_lat=(0.0, 0.0), sigma_los=(0.0, 0.0),
                        calib_pos=0.0, calib_rot=0.0, vel_noise=(0.0, 0.0), vel_noise_r=0.0, yaw_noise=(0.0, 0.0),
                        yaw_offset=0.0, drop_prob=(0.0, 0.0))
NOISE_FREE_BASE = dict(mocap_delay=(0.015, 0.015), mocap_pos_noise=(0.0, 0.0), mocap_rot_noise=(0.0, 0.0),
                       mocap_calib_pos=0.0, mocap_calib_rot=0.0, mocap_drop_prob=(0.0, 0.0), imu_delay=(0.01, 0.01),
                       ahrs_model='none', imu_model='zero')
CASES = [('calm', 'L1', 'scripted'), ('waves', 'L1', 'scripted'), ('waves', 'L2', 'scripted'),
         ('calm', 'L1', 'actor'), ('waves', 'L1', 'actor'), ('waves', 'L2', 'actor')]
TOL = 5e-4          # [abs] inputs, actions, joint commands: float32 rounding (the velocity terms divide by 1/120 s)
TOL_ACTOR = 2e-2    # [abs] with the actor in the loop: its sensitivity grows the rounding over the episode
TOL_EARLY = 5e-4    # [abs] the first 10 steps of an actor episode


class OursAdapter:
    def __init__(self, ck, urdf, level, case):
        self.case = case
        self.agent = Agent(ck, urdf, level, 'model', seed=0, base_params=case['base_params'],
                           drone_params=case['drone_params'])
        self.ref = torch.tensor([sc.REST_POS]) + sc.rot.quat_apply(sc.rest_quat()[None], torch.tensor([sc.DRONE_REST]))

    def _state(self, s):
        keys = State.__dataclass_fields__
        return State(**{k: v for k, v in s.items() if k in keys}, drone_reference=self.ref)

    def reset(self, s):
        b = self.agent.base
        past = None
        if b.l2_imu:
            past = sc.hp_past(self.case['kind'], s['time'], b.history_length, self.agent.step_dt,
                              float(b.p['imu_delay'][0]))
        self.agent.reset(s['q'], s['gripper_angle'], s['rest'], past)

    def observe(self, s):
        return self.agent.observe(self._state(s), s['rest'])

    def act(self, s, action=None):
        return self.agent.act(self._state(s), action)

    def physics(self, s, rest):
        return self.agent.physics_tick(rest)

    def judge(self, s):
        _, reasons = self.agent.judge_step(self._state(s))
        return self.agent.judge.phase, reasons


def run_isaac(python, ck_path, case, tmp):
    cj, out = tmp / f'case_{case["name"]}.json', tmp / f'ref_{case["name"]}.pt'
    cj.write_text(json.dumps(case))
    r = subprocess.run([python, str(PKG / 'scripts' / 'isaac_reference.py'), '--checkpoint', str(ck_path),
                        '--case', str(cj), '--out', str(out)], capture_output=True, text=True)
    if r.returncode != 0:
        sys.exit(f'isaac_reference.py failed:\n{r.stdout[-3000:]}\n{r.stderr[-5000:]}')
    return torch.load(out, weights_only=False)


def term_slices(names):
    out, i = {}, 0
    for n in names:
        out[n] = slice(i, i + TERMS[n])
        i += TERMS[n]
    return out


def main():
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    ap.add_argument('--source', required=True, help='drone_grasp_rl checkout (read only)')
    ap.add_argument('--checkpoint', required=True, help='<run>/model_<n>.pt with <run>/params/env.yaml')
    ap.add_argument('--isaac-python', default='', help="default: <source>/.venv/bin/python")
    ap.add_argument('--steps', type=int, default=300, help='policy steps per episode (300 = 10 s)')
    ap.add_argument('--debug', action='store_true', help='print the per-step differences')
    a = ap.parse_args()
    src = Path(a.source).expanduser().resolve()
    python = a.isaac_python or str(src / '.venv' / 'bin' / 'python')
    ck = Checkpoint(a.checkpoint)
    print(ck.summary())
    arm = ck.action_cfg('arm_action')
    joints = list(arm['joint_names'])
    urdf_isaac = arm['urdf_path']
    if not Path(urdf_isaac).is_file():   # the run was trained elsewhere: the same file in this checkout
        urdf_isaac = str(src / urdf_isaac.split('drone_grasp_rl/', 1)[-1])
    results = []

    # 1. copied kinematics
    r = subprocess.run([sys.executable, str(PKG / 'scripts' / 'import_isaac_rl.py'), '--source', str(src), '--check'],
                       capture_output=True, text=True)
    results.append(('kinematics copy unchanged', r.returncode == 0, r.stdout.strip()))

    # 2. Gazebo description vs Isaac URDF
    xr = subprocess.run(['xacro', str(RB10_XACRO)], capture_output=True, text=True)
    if xr.returncode != 0:
        results.append(('Gazebo URDF = Isaac URDF (arm)', False, f'xacro failed: {xr.stderr[-300:]}'))
    else:
        with tempfile.NamedTemporaryFile('w', suffix='.urdf', delete=False) as f:
            f.write(xr.stdout)
        g = torch.Generator().manual_seed(1)
        worst = {}
        for tip in ('rh_p12_rn_tcp', 'rh_p12_rn_base', 'wrist_camera'):
            ki = SerialArmKinematics(urdf_isaac, 'link0', tip, joints)
            kg = SerialArmKinematics(f.name, 'link0', tip, joints)
            q = ki.lower + (ki.upper - ki.lower) * torch.rand(500, len(joints), generator=g)
            (pi, ri), (pg, rg) = ki.fk(q), kg.fk(q)
            worst[tip] = (float((pi - pg).norm(dim=-1).max()), float((ri - rg).abs().max()))
            lim = float((ki.lower - kg.lower).abs().max().maximum((ki.upper - kg.upper).abs().max()))
        Path(f.name).unlink()
        ok = all(p < 1e-5 and r_ < 1e-5 for p, r_ in worst.values()) and lim < 1e-6
        results.append(('Gazebo URDF = Isaac URDF (arm)', ok, ', '.join(
            f'{k} {p * 1000:.4f} mm / {r_:.1e}' for k, (p, r_) in worst.items()) + f'; limits {lim:.1e} rad'))

    # 3 + 4. actor and episodes
    names = [k for k, _ in ck.policy_terms()]
    sl = term_slices(names)
    measure.IMU_NOISE_MODELS['zero'] = ZERO_IMU
    q0 = [float(ck.env['scene']['robot']['init_state']['joint_pos'][n]) for n in joints]
    with tempfile.TemporaryDirectory() as td:
        tmp = Path(td)
        probe = torch.randn(2000, ck.actor.num_obs, generator=torch.Generator().manual_seed(2)) * ck.actor.std * 2 \
            + ck.actor.mean
        torch.save(probe, tmp / 'probe.pt')
        for kind, level, policy in CASES:
            name = f'{kind}_{level}_{policy}'
            case = dict(name=name, kind=kind, steps=a.steps, q0=q0, joint_names=joints, urdf_isaac=urdf_isaac,
                        term_names=names, num_obs=ck.actor.num_obs, seed=0, drone_params=NOISE_FREE_DRONE,
                        base_params=dict(NOISE_FREE_BASE, l2_prob=1.0 if level == 'L2' else 0.0),
                        noise_models={'zero': ZERO_IMU}, probe=str(tmp / 'probe.pt'), policy=policy)
            ref = run_isaac(python, a.checkpoint, case, tmp)
            ours = sc.run(OursAdapter(ck, urdf_isaac, level, case), kind, a.steps, q0, SerialArmKinematics,
                          urdf_isaac, joints, ck.physics_dt, int(round(ck.step_dt / ck.physics_dt)), policy=policy)
            if 'probe_out' in ref and name == 'calm_L1_scripted':
                d = float((ck.actor(probe) - ref['probe_out']).abs().max())
                results.append(('actor = RSL-RL MLPModel', d < 1e-5, f'2000 random inputs, max |diff| {d:.1e}'))
            n = min(ref['obs'].shape[0], ours['obs'].shape[0])
            if a.debug:
                dd = (ref['obs'][:n] - ours['obs'][:n]).abs()
                print(f'  {name} per-step max |diff| of the input: ' + ' '.join(
                    f'{i}:{float(dd[i].max()):.0e}' for i in list(range(0, 12)) + list(range(12, n, 6))))
                worst = {t: int(dd[:, s_].amax(1).argmax()) for t, s_ in sl.items()}
                print('   ', {t: [round(float(dd[:12, s_].max()), 8)] for t, s_ in sl.items()})
            diffs = {t: float((ref['obs'][:n, s_] - ours['obs'][:n, s_]).abs().max()) for t, s_ in sl.items()}
            m = min(ref['action'].shape[0], ours['action'].shape[0])
            da = float((ref['action'][:m] - ours['action'][:m]).abs().max())
            k = min(ref['q_cmd'].shape[0], ours['q_cmd'].shape[0])
            dq = float((ref['q_cmd'][:k] - ours['q_cmd'][:k]).abs().max())
            same_len = ref['obs'].shape[0] == ours['obs'].shape[0]
            same_phase = same_len and bool((ref['phase'] == ours['phase']).all())
            end_r, end_o = (ref['reasons'][-1] if ref['reasons'] else []), (ours['reasons'][-1] if ours['reasons'] else [])
            worst_t = max(diffs, key=diffs.get)
            tol = TOL if policy == 'scripted' else TOL_ACTOR
            early = float((ref['obs'][:11] - ours['obs'][:11]).abs().max())
            ok = (max(diffs.values()) < tol and da < tol and dq < tol and same_phase and end_r == end_o
                  and early < TOL_EARLY)
            results.append((f'episode {name}', ok,
                            f'{m} steps, end {end_o} (Isaac {end_r}), phases '
                            f'{"same" if same_phase else "DIFFER"}; max |diff| input {diffs[worst_t]:.1e} ({worst_t}; '
                            f'first 10 steps {early:.1e}), '
                            f'action {da:.1e}, joint command {dq:.1e} rad; phases visited '
                            f'{sorted(set(ours["phase"].tolist()))}'))
            if not ok:
                print(f'  {name} per-term max |diff|: ' + ', '.join(f'{t} {v:.1e}' for t, v in diffs.items()))
                for t, s_ in sl.items():
                    dd = (ref['obs'][:n, s_] - ours['obs'][:n, s_]).abs().amax(dim=1)
                    bad = (dd > tol).nonzero()
                    if len(bad):
                        i = int(bad[0])
                        print(f'    {t}: first step over tol {i}: ref {ref["obs"][i, s_].tolist()} '
                              f'ours {ours["obs"][i, s_].tolist()}')
    w = max(len(r[0]) for r in results)
    print()
    for name, ok, info in results:
        print(f'{"PASS" if ok else "FAIL"}  {name:<{w}}  {info}')
    print('\nALL PASS' if all(r[1] for r in results) else '\nSOME CHECKS FAILED')
    sys.exit(0 if all(r[1] for r in results) else 1)


if __name__ == '__main__':
    main()
