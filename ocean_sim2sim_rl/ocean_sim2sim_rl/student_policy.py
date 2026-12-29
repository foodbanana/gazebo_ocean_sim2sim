"""drone_grasp_rl v2 image student (RSL-RL 5.5 distillation run, ``student_state_dict``).

The network is drone_grasp_rl's own ``StudentModel`` (``isaac_rl/student_models.py``, copied unchanged by
``scripts/import_isaac_rl.py``), built with the run's ``params/agent.yaml`` ``student:`` arguments exactly as RSL-RL's
``Distillation.construct_algorithm`` does, and run deterministically (the distribution mean, as drone_grasp_rl's
evaluation). It reads five observation groups (shapes for one env, batch added here):

  student          (93,)            the teacher's 56 inputs with the predictor slot ``future`` (37) after ``base``
  student_history  (15, 37)         last 0.5 s, row 0 oldest: drone 13 | base 14 | tcp_pos 3 | tcp_target 3 | actions 4
  student_future   (48,)            predicted grasp-point error e(tau), tau = 0, 0.1, ..., 1.5 s (GRU input)
  student_image    (4, 96, 128)     wrist RGB / 255 + depth / 1.5 (0 outside 0.29 - 1.5 m)
  student_memory   (63,)            9 grasp candidate tokens x 7

The GRU keeps a state between steps: :meth:`reset` at every episode start (Isaac: ``policy.reset(dones)``).
"""
from pathlib import Path

import torch

from .policy import load_yaml

GROUPS = ('student', 'student_history', 'student_future', 'student_image', 'student_memory')


def is_student_run(agent):
    """True for a distillation run whose student is drone_grasp_rl's StudentModel."""
    return str((agent.get('student') or {}).get('class_name', '')).endswith('student_models:StudentModel')


def group_shapes(agent, state_dict):
    """Per-env shapes of the student's groups, from the model arguments and the checkpoint's normalizers."""
    sd = state_dict
    cfg = agent['student']
    img = cfg['token_groups']['student_image']
    mem = cfg['token_groups']['student_memory']
    hist_f = sd['history.normalizer._mean'].numel()
    conv_in = sd['history.out.0.weight'].shape[1] // 32          # 32 x ceil(steps / 2)
    return {'student': (sd['obs_normalizer._mean'].numel(),),
            'student_history': (2 * conv_in - 1 if conv_in > 1 else 1, hist_f),
            'student_future': (sd['gru_normalizer._mean'].numel(),),
            'student_image': (int(img['features']), *[int(v) for v in img['image_size']]),
            'student_memory': (int(mem['tokens']) * int(mem['features']),)}


class StudentActor:
    """The run's StudentModel, one env, deterministic, GRU state kept between :meth:`step` calls."""

    def __init__(self, agent, state_dict, num_actions=4, history_steps=None):
        from tensordict import TensorDict                     # noqa: PLC0415  (only needed for students)
        from .isaac_rl.student_models import StudentModel     # noqa: PLC0415
        cfg = {k: v for k, v in agent['student'].items() if k != 'class_name'}
        obs_groups = {'student': list(agent['obs_groups']['student']), 'teacher': ['policy']}
        if tuple(obs_groups['student']) != GROUPS:
            raise ValueError(f'student reads {obs_groups["student"]}; supported: {list(GROUPS)}')
        self.shapes = group_shapes(agent, state_dict)
        if history_steps is not None:
            self.shapes['student_history'] = (int(history_steps), self.shapes['student_history'][1])
        dummy = TensorDict({k: torch.zeros(1, *s) for k, s in self.shapes.items()} | {'policy': torch.zeros(1, 56)},
                           batch_size=[1])
        self.TensorDict = TensorDict
        self.model = StudentModel(dummy, obs_groups, 'student', num_actions, **cfg)
        self.model.load_state_dict(state_dict, strict=True)
        self.model.eval()
        self.num_actions = num_actions
        self.reset()

    def reset(self):
        """Episode start: GRU state 0."""
        self.model.reset(torch.ones(1, dtype=torch.bool))

    @property
    def hidden(self):
        h = self.model.get_hidden_state()
        return None if h is None else h.detach().clone()

    @torch.no_grad()
    def step(self, groups):
        """groups: {name: per-env array/tensor of shape self.shapes[name]} -> action (num_actions,) tensor."""
        td = {}
        for k in GROUPS:
            v = torch.as_tensor(groups[k], dtype=torch.float32)
            if tuple(v.shape) != self.shapes[k]:
                raise ValueError(f'{k}: shape {tuple(v.shape)}, expected {self.shapes[k]}')
            td[k] = v.unsqueeze(0)
        return self.model(self.TensorDict(td, batch_size=[1]))[0]


def load_student(path):
    """(StudentActor, env cfg, agent cfg, checkpoint dict) of ``.../<run>/model_<n>.pt`` (checks; the node uses
    :class:`.policy.Checkpoint`)."""
    path = Path(path).expanduser().resolve()
    run = path.parent
    agent = load_yaml(run / 'params' / 'agent.yaml')
    env = load_yaml(run / 'params' / 'env.yaml')
    if not is_student_run(agent):
        raise ValueError(f'{path}: not a StudentModel run (agent.yaml student.class_name)')
    ck = torch.load(path, map_location='cpu', weights_only=False)
    hist = (env['observations']['student_history'].get('drone') or {}).get('history_length')
    return StudentActor(agent, ck['student_state_dict'], history_steps=hist), env, agent, ck
