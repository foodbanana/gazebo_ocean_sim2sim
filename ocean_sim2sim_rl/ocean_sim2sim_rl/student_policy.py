"""drone_grasp_rl v2 image student (RSL-RL 5.5 distillation run, ``student_state_dict``).

The network is one of drone_grasp_rl's student models (``isaac_rl/student_models.py``, copied unchanged by
``scripts/import_isaac_rl.py``; :data:`MODELS`), built with the run's ``params/agent.yaml`` ``student:`` arguments
exactly as RSL-RL's ``Distillation.construct_algorithm`` does, and run deterministically (the distribution mean, as
drone_grasp_rl's evaluation). It reads the observation groups of the run's ``obs_groups.student``, a set of
:data:`GROUPS` (shapes for one env, batch added here):

  student          (93,)            the teacher's 56 inputs with the predictor slot ``future`` (37) after ``base``;
                   (56,)            the teacher's 56 inputs alone (tasks ``-Student``: no ``future`` slot)
  student_history  (15, 37)         last 0.5 s, row 0 oldest: drone 13 | base 14 | tcp_pos 3 | tcp_target 3 | actions 4
  student_future   (48,)            predicted grasp-point error e(tau), tau = 0, 0.1, ..., 1.5 s (GRU input)
  student_image    (4, 96, 128)     wrist RGB / 255 + depth / 1.5 (0 outside 0.29 - 1.5 m)
  student_memory   (63,)            9 grasp candidate tokens x 7

  StudentModel         Ours-C (2-R+M, ``rsl_rl_gru_m_cfg_entry_point``): all five groups, GRU over student_future
  FrameAttentionModel  candidate 9 (``rsl_rl_frames_cfg_entry_point``): student, student_history, student_image;
                       self-attention over the last ``frames`` steps' tokens
  CnnGruModel          candidate 7-R (``rsl_rl_cnn_gru_cfg_entry_point``): the same three groups; GRU over the query
                       input and the pooled image vector

The recurrent state (GRU, or the past frame tokens) is kept between steps: :meth:`reset` at every episode start
(Isaac: ``policy.reset(dones)``).
"""
from pathlib import Path

import torch

from .policy import load_yaml

GROUPS = ('student', 'student_history', 'student_future', 'student_image', 'student_memory')
MODELS = ('StudentModel', 'FrameAttentionModel', 'CnnGruModel')
REQUIRED = ('student', 'student_history', 'student_image')


def model_name(agent):
    """Name of the run's student model class if it is one of :data:`MODELS`, else None."""
    cls = str((agent.get('student') or {}).get('class_name', ''))
    mod, _, name = cls.rpartition(':')
    return name if mod.endswith('student_models') and name in MODELS else None


def is_student_run(agent):
    """True for a distillation run whose student is one of drone_grasp_rl's student models (:data:`MODELS`)."""
    return model_name(agent) is not None


def student_groups(agent):
    """The groups the run's student reads, in its order, checked against :data:`GROUPS`."""
    groups = tuple(agent['obs_groups']['student'])
    if not set(REQUIRED) <= set(groups) <= set(GROUPS) or len(set(groups)) != len(groups):
        raise ValueError(f'student reads {list(groups)}; supported: {list(REQUIRED)} plus any of '
                         f'{[g for g in GROUPS if g not in REQUIRED]}')
    return groups


def group_shapes(agent, state_dict):
    """Per-env shapes of the student's groups, from the model arguments and the checkpoint's normalizers."""
    sd = state_dict
    cfg = agent['student']
    img = cfg['token_groups']['student_image']
    hist_f = sd['history.normalizer._mean'].numel()
    conv_in = sd['history.out.0.weight'].shape[1] // 32          # 32 x ceil(steps / 2)
    shapes = {'student': (sd['obs_normalizer._mean'].numel(),),
              'student_history': (2 * conv_in - 1 if conv_in > 1 else 1, hist_f),
              'student_image': (int(img['features']), *[int(v) for v in img['image_size']])}
    groups = student_groups(agent)
    if 'student_future' in groups:
        shapes['student_future'] = (sd['gru_normalizer._mean'].numel(),)
    if 'student_memory' in groups:
        mem = cfg['token_groups']['student_memory']
        shapes['student_memory'] = (int(mem['tokens']) * int(mem['features']),)
    return {g: shapes[g] for g in groups}


class StudentActor:
    """The run's student model, one env, deterministic, recurrent state kept between :meth:`step` calls."""

    def __init__(self, agent, state_dict, num_actions=4, history_steps=None):
        from tensordict import TensorDict                     # noqa: PLC0415  (only needed for students)
        from .isaac_rl import student_models                  # noqa: PLC0415
        self.model_name = model_name(agent)
        if self.model_name is None:
            raise ValueError(f'student class {agent["student"].get("class_name")}; supported: {list(MODELS)}')
        cfg = {k: v for k, v in agent['student'].items() if k != 'class_name'}
        self.groups = student_groups(agent)
        obs_groups = {'student': list(self.groups), 'teacher': ['policy']}
        self.shapes = group_shapes(agent, state_dict)
        if history_steps is not None:
            self.shapes['student_history'] = (int(history_steps), self.shapes['student_history'][1])
        dummy = TensorDict({k: torch.zeros(1, *s) for k, s in self.shapes.items()} | {'policy': torch.zeros(1, 56)},
                           batch_size=[1])
        self.TensorDict = TensorDict
        self.model = getattr(student_models, self.model_name)(dummy, obs_groups, 'student', num_actions, **cfg)
        self.model.load_state_dict(state_dict, strict=True)
        self.model.eval()
        self.num_actions = num_actions
        self.reset()

    def reset(self):
        """Episode start: recurrent state 0 (GRU state; FrameAttentionModel: no valid past frame)."""
        self.model.reset(torch.ones(1, dtype=torch.bool))

    @property
    def hidden(self):
        """The recurrent state after the last step: GRU state tensor, FrameAttentionModel (frame tokens, valid), or
        None (before the first step of a FrameAttentionModel, or no recurrence)."""
        h = self.model.get_hidden_state()
        if h is None:
            return None
        return tuple(x.detach().clone() for x in h) if isinstance(h, tuple) else h.detach().clone()

    @torch.no_grad()
    def step(self, groups):
        """groups: {name: per-env array/tensor of shape self.shapes[name]} for :attr:`groups` -> action
        (num_actions,) tensor."""
        td = {}
        for k in self.groups:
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
        raise ValueError(f'{path}: not a student model run (agent.yaml student.class_name; supported {list(MODELS)})')
    ck = torch.load(path, map_location='cpu', weights_only=False)
    hist = (env['observations']['student_history'].get('drone') or {}).get('history_length')
    return StudentActor(agent, ck['student_state_dict'], history_steps=hist), env, agent, ck
