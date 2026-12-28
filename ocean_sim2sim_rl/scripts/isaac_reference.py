#!/usr/bin/env python3
"""Reference half of the offline parity check: the drone_grasp_rl v2 classes themselves on the synthetic episode.

Run by scripts/check_rl_offline.py with drone_grasp_rl's own Python (its venv has Isaac Lab, RSL-RL and the task
code; the Isaac Sim app is not started: the task's action, observation and termination terms are torch code that runs
on a small stand-in for the env). It only reads drone_grasp_rl. Writes the per-step outputs to --out (torch.save).

  <drone_grasp_rl>/.venv/bin/python scripts/isaac_reference.py --checkpoint <run>/model_<n>.pt --case case.json \
      --out ref.pt
"""
import argparse
import json
import sys
from pathlib import Path
from types import SimpleNamespace

import torch

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))          # ocean_sim2sim_rl (torch-only modules)
from ocean_sim2sim_rl import offline_scenario as sc                   # noqa: E402
from ocean_sim2sim_rl.policy import load_yaml                         # noqa: E402

from isaaclab.managers import ObservationTermCfg, TerminationTermCfg  # noqa: E402
from rsl_rl.models.mlp_model import MLPModel                          # noqa: E402
from tensordict import TensorDict                                     # noqa: E402

from drone_grasp_rl.assets import base_imu                            # noqa: E402
from drone_grasp_rl.tasks.grasp_v2 import kinematics                  # noqa: E402
from drone_grasp_rl.tasks.grasp_v2.mdp import actions, judge, observations, sensors, terminations  # noqa: E402


class Arr:
    def __init__(self, t):
        self.torch = t


class Robot:
    def __init__(self, joint_names, body_names):
        self.joint_names, self.body_names = joint_names, body_names
        self.data = SimpleNamespace()

    def find_joints(self, names, preserve_order=False):
        return [self.joint_names.index(n) for n in names], list(names)

    def set_joint_position_target_index(self, target, joint_ids):
        pass

    def set_joint_velocity_target_index(self, target, joint_ids):
        pass


class Manager:
    def __init__(self):
        self._terms = {}

    def get_term(self, name):
        return self._terms[name]


class BaseMotion:
    """Stand-in for StewartV2Motion with warm_start: the synthetic base motion."""

    def __init__(self, kind):
        self.kind = kind
        self.cfg = SimpleNamespace(warm_start=True)
        self.time = torch.zeros(1)
        self.amplitude_scale = 1.0
        self.motion = SimpleNamespace(past_pose=self.past_pose)

    def base_pose_rest(self, ids):
        _, _, _, _, (t, q) = sc.base_pose(float(self.time[0]), self.kind)
        return t, q

    def past_pose(self, ids, t):
        out = torch.zeros(1, 6, t.shape[1])
        for i in range(t.shape[1]):
            (x, y, z, r, p, w), _ = sc.base_motion(float(t[0, i]), self.kind)
            out[0, :, i] = torch.tensor([x, y, z, r, p, w])
        return out

    def reset(self, env_ids=None):
        pass


class IsaacAdapter:
    def __init__(self, ck_path, case):
        env_yaml = load_yaml(Path(ck_path).parent / 'params' / 'env.yaml')
        self.case = case
        ck = torch.load(ck_path, map_location='cpu', weights_only=False)
        agent_yaml = load_yaml(Path(ck_path).parent / 'params' / 'agent.yaml')
        a = agent_yaml['actor']
        dist = dict(a['distribution_cfg'])
        self.actor = MLPModel(TensorDict({'policy': torch.zeros(1, case['num_obs'])}, batch_size=[1]),
                              {'actor': ['policy']}, 'actor', 4, a['hidden_dims'], a['activation'],
                              a['obs_normalization'], dist)
        self.actor.load_state_dict(ck['actor_state_dict'])
        self.actor.eval()

        arm_names = case['joint_names']
        self.robot = Robot(arm_names + ['rh_r1_joint'], ['link0', 'rh_p12_rn_base', 'wrist_camera'])
        self.drone = Robot([], ['body'])
        env = self.env = SimpleNamespace()
        env.num_envs, env.device, env.sim = 1, 'cpu', None
        env.physics_dt = float(env_yaml['sim']['dt'])
        env.step_dt = env.physics_dt * int(env_yaml['decimation'])
        env.scene = {'robot': self.robot, 'drone': self.drone}
        self.contact = SimpleNamespace(data=SimpleNamespace(net_forces_w=Arr(torch.zeros(1, 1, 3))))
        env.scene = type('Scene', (dict,), {})(env.scene)
        env.scene.sensors = {'drone_contact': self.contact}
        env.episode_length_buf = torch.zeros(1, dtype=torch.long)
        env.common_step_counter = 0
        env.max_episode_length = int(round(float(env_yaml['episode_length_s']) / env.step_dt))
        env.action_manager = Manager()
        env.observation_manager = SimpleNamespace(active_terms={'policy': case['term_names']},
                                                  _group_obs_term_cfgs={'policy': []})
        env.termination_manager = SimpleNamespace(get_term_cfg=lambda name: self.term_cfgs[name])

        # the robot at the rest pose when the managers are built (as Isaac: after the first reset, platform at rest)
        q0 = torch.tensor([case['q0']])
        self.bodies = sc.Bodies(kinematics.SerialArmKinematics, case['urdf_isaac'], arm_names)
        self.motion = BaseMotion(case['kind'])
        self._set(sc.state_dict(0.0, 'calm', q0, torch.zeros_like(q0), 0.0, self.bodies))
        self.robot.data.default_joint_pos = Arr(torch.cat([q0, torch.zeros(1, 1)], dim=-1))
        hover = SimpleNamespace(reference_pos_w=torch.tensor([sc.REST_POS]) + sc.rot.quat_apply(
            sc.rest_quat()[None], torch.tensor([sc.DRONE_REST])))
        env.action_manager._terms['base_motion'] = self.motion
        arm_cfg_d = {k: v for k, v in env_yaml['actions']['arm_action'].items() if k != 'class_type'}
        arm_cfg_d['urdf_path'] = case['urdf_isaac']
        arm_cfg_d.update(case.get('arm_override', {}))
        self.arm = actions.TcpIncrementAction(actions.TcpIncrementActionCfg(**arm_cfg_d), env)
        env.action_manager._terms['arm_action'] = self.arm
        g = env_yaml['actions']['gripper_action']
        self.grip = SimpleNamespace(closing=torch.zeros(1, dtype=torch.bool), threshold=g['close_threshold'],
                                    raw=torch.zeros(1, 1))
        env.action_manager._terms['gripper_action'] = self.grip
        env.action_manager._terms['drone_hover'] = hover

        obs = env_yaml['observations']['policy']
        dp = dict(obs['drone']['params'] or {})
        dp.update(case['drone_params'])
        bp = dict(obs['base']['params'] or {})
        bp.update(case['base_params'])
        self.dparams, self.bparams = dp, bp
        self.drone_term = sensors.drone_estimate(ObservationTermCfg(func=sensors.drone_estimate, params=dp), env)
        self.base_term = sensors.base_measurement(ObservationTermCfg(func=sensors.base_measurement, params=bp), env)
        cfgs = env.observation_manager._group_obs_term_cfgs['policy']
        for name in case['term_names']:
            func = {'drone': self.drone_term, 'base': self.base_term}.get(name, None)
            cfgs.append(SimpleNamespace(func=func))

        terms = env_yaml['terminations']
        jp = {k: v for k, v in terms['grasp_success']['params'].items()}
        self.jparams = jp
        jcfg = TerminationTermCfg(func=judge.grasp_judge, params=jp)
        self.gj = judge.grasp_judge(jcfg, env)
        jcfg.func = self.gj
        self.term_cfgs = {'grasp_success': jcfg}
        self.term_params = {k: (v.get('params') or {}) for k, v in terms.items() if isinstance(v, dict)}
        pp = self.term_params['propeller_strike']
        self.prop = terminations.propeller_strike(TerminationTermCfg(func=terminations.propeller_strike, params=pp),
                                                  env)
        self.left = terminations.left_after_near(TerminationTermCfg(func=terminations.left_after_near, params={}),
                                                 env)

    # -- the world state into the stand-ins --
    def _set(self, s):
        r = self.robot.data
        q = torch.cat([s['q'], torch.tensor([[float(s['gripper_angle'])]])], dim=-1)
        r.joint_pos = Arr(q)
        r.joint_vel = Arr(torch.cat([s['qd'], torch.zeros(1, 1)], dim=-1))
        r.body_link_pose_w = Arr(torch.stack([torch.cat([s['base_pos'], s['base_quat']], -1),
                                              torch.cat([s['gripper_pos'], s['gripper_quat']], -1),
                                              torch.cat([s['camera_pos'], s['camera_quat']], -1)], dim=1))
        r.body_link_lin_vel_w = Arr(torch.stack([s['base_lin_vel'], s['gripper_lin_vel'], torch.zeros(1, 3)], 1))
        r.body_link_ang_vel_w = Arr(torch.stack([s['base_ang_vel'], s['gripper_ang_vel'], torch.zeros(1, 3)], 1))
        d = self.drone.data
        d.root_pos_w, d.root_quat_w = Arr(s['drone_pos']), Arr(s['drone_quat'])
        d.root_lin_vel_w, d.root_ang_vel_w = Arr(s['drone_lin_vel']), Arr(s['drone_ang_vel'])
        d.body_link_pose_w = Arr(torch.cat([s['drone_pos'], s['drone_quat']], -1)[:, None])
        d.body_link_lin_vel_w = Arr(s['drone_lin_vel'][:, None])
        d.body_link_ang_vel_w = Arr(s['drone_ang_vel'][:, None])
        self.motion.time = torch.tensor([float(s['time'])])

    def reset(self, s):
        self._set(s)
        self.robot.data.default_joint_pos = Arr(torch.cat([s['q'], torch.zeros(1, 1)], dim=-1))
        torch.manual_seed(self.case['seed'])
        self.drone_term.reset()
        self.base_term.reset()
        self.arm.reset()
        self.grip.closing[:] = False
        self.grip.raw[:] = 0.0
        self.gj.reset()
        self.left.reset()
        self.env.episode_length_buf[:] = 0

    def observe(self, s):
        self._set(s)
        env, r = self.env, self.robot.data
        d = self.drone_term(env, **self.dparams)
        b = self.base_term(env, **self.bparams)
        parts = {
            'arm_joint_pos': r.joint_pos.torch[:, :6], 'arm_joint_vel': r.joint_vel.torch[:, :6],
            'gripper_pos': r.joint_pos.torch[:, 6:7], 'gripper_closing': self.grip.closing.float()[:, None],
            'tcp_pos': observations.tcp_pos_b(env), 'tcp_target': observations.tcp_target_b(env), 'drone': d,
            'base': b, 'actions': torch.cat([self.arm._raw, self.grip.raw], dim=-1),
            'phase': torch.nn.functional.one_hot(self.gj.phase.clamp(max=2), 3).float(),
            'gripper_yaw': observations.gripper_yaw_error(env),
        }
        self.obs = torch.cat([parts[k].float() for k in self.case['term_names']], dim=-1)
        return self.obs

    def act(self, s, action=None):
        self._set(s)
        with torch.no_grad():
            a = self.actor(TensorDict({'policy': self.obs}, batch_size=[1])) if action is None else action
        self.arm.process_actions(a[:, :3])
        self.grip.raw = a[:, 3:4].clone()
        self.grip.closing |= a[:, 3] < self.grip.threshold
        return a, (1.1351 if bool(self.grip.closing[0]) else 0.0)

    def physics(self, s, rest):
        self._set(s)
        self.arm.apply_actions()
        return self.arm.q_cmd.clone(), self.arm.qd_cmd.clone()

    def judge(self, s):
        self._set(s)
        env = self.env
        env.episode_length_buf += 1
        env.common_step_counter += 1
        held = self.gj(env, **self.jparams)
        reasons = []
        if bool(held[0]):
            reasons.append('success')
        if bool(self.gj.failed_now[0]):
            reasons.append('failed:' + ('missed', 'timeout', 'slip', 'opened')[int(self.gj.fail_reason[0]) - 1])
        tp = self.term_params
        checks = [('drone_collision', lambda: terminations.drone_collision(env, **tp['drone_collision'])),
                  ('drone_pushed_closing', lambda: terminations.drone_pushed(env, **tp['drone_pushed_closing'])),
                  ('propeller_strike', lambda: self.prop(env, **tp['propeller_strike'])),
                  ('left_after_near', lambda: self.left(env, **tp['left_after_near'])),
                  ('workspace_exit', lambda: terminations.workspace_exit(env, **tp['workspace_exit'])),
                  ('drone_lost', lambda: terminations.drone_lost(env, **tp['drone_lost']))]
        for name, f in checks:
            if bool(f()[0]):
                reasons.append(name)
        if not reasons and int(env.episode_length_buf[0]) >= env.max_episode_length:
            reasons.append('time_out')
        return int(self.gj.phase[0]), reasons


def main():
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    ap.add_argument('--checkpoint', required=True)
    ap.add_argument('--case', required=True, help='case JSON written by check_rl_offline.py')
    ap.add_argument('--out', required=True)
    a = ap.parse_args()
    case = json.loads(Path(a.case).read_text())
    for name, spec in case.get('noise_models', {}).items():
        base_imu.IMU_NOISE_MODELS[name] = spec
    ad = IsaacAdapter(a.checkpoint, case)
    out = sc.run(ad, case['kind'], case['steps'], case['q0'], kinematics.SerialArmKinematics, case['urdf_isaac'],
                 case['joint_names'], ad.env.physics_dt, int(round(ad.env.step_dt / ad.env.physics_dt)),
                 policy=case['policy'])
    if case.get('probe'):
        with torch.no_grad():
            out['probe_out'] = ad.actor(TensorDict({'policy': torch.load(case['probe'])}, batch_size=[2000]))
    torch.save(out, a.out)
    print(f'reference: {out["action"].shape[0]} steps, end {out["reasons"][-1] if out["reasons"] else "-"}')


if __name__ == '__main__':
    main()
