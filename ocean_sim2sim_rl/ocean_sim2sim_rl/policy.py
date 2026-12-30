"""drone_grasp_rl v2 checkpoint (RSL-RL 5.5) and the run's settings (``params/env.yaml``).

Checkpoint: ``model_<n>.pt`` of a teacher (``OnPolicyRunner``: ``actor_state_dict`` = ``MLPModel``, ``obs_normalizer``
empirical mean / std, ``mlp`` Linear-ELU-...-Linear, Gaussian ``distribution.std_param``) or of an image student
(``DistillationRunner``: ``student_state_dict`` = one of drone_grasp_rl's student models, :mod:`.student_policy`). The
policy runs deterministically (the mean), as drone_grasp_rl's evaluation (``runner.get_inference_policy``).

Settings: the run folder ``<run>/params/env.yaml`` (written by Isaac Lab at the start of training) has the observation
terms in order, the action, judge and termination parameters; a term's ``params`` only list what the task overrides
(the rest are the function defaults, :mod:`.isaac_defaults`).
"""
from pathlib import Path

import torch
import yaml


class _Loader(yaml.SafeLoader):
    """SafeLoader that reads the Python tags Isaac Lab writes (tuples, slices, ...) as plain values."""


def _python_tag(loader, suffix, node):
    if isinstance(node, yaml.SequenceNode):
        return tuple(loader.construct_sequence(node, deep=True))
    if isinstance(node, yaml.MappingNode):
        return loader.construct_mapping(node, deep=True)
    return loader.construct_scalar(node)


_Loader.add_multi_constructor('tag:yaml.org,2002:python/', _python_tag)


def load_yaml(path):
    with open(path, encoding='utf-8') as f:
        return yaml.load(f, Loader=_Loader)


class Actor(torch.nn.Module):
    """RSL-RL ``MLPModel`` actor: normalizer + MLP, deterministic output (the Gaussian mean)."""

    def __init__(self, state_dict, activation='elu'):
        super().__init__()
        sd = state_dict
        self.register_buffer('mean', sd['obs_normalizer._mean'].reshape(-1).float())
        self.register_buffer('std', sd['obs_normalizer._std'].reshape(-1).float())
        layers, i = [], 0
        act = {'elu': torch.nn.ELU, 'relu': torch.nn.ReLU, 'tanh': torch.nn.Tanh}[activation]
        while f'mlp.{i}.weight' in sd:
            w, b = sd[f'mlp.{i}.weight'], sd[f'mlp.{i}.bias']
            lin = torch.nn.Linear(w.shape[1], w.shape[0])
            lin.weight.data.copy_(w)
            lin.bias.data.copy_(b)
            layers.append(lin)
            i += 2
            if f'mlp.{i}.weight' in sd:
                layers.append(act())
        if not layers:
            raise ValueError('checkpoint actor has no mlp.* layers')
        self.mlp = torch.nn.Sequential(*layers)
        self.num_obs, self.num_actions = layers[0].in_features, layers[-1].out_features

    @torch.no_grad()
    def forward(self, obs):
        # rsl_rl EmpiricalNormalization: (x - mean) / (std + eps), eps = 1e-2
        return self.mlp((obs - self.mean) / (self.std + 1e-2))


class Checkpoint:
    """Actor + run settings of one checkpoint ``.../<run>/model_<n>.pt``."""

    def __init__(self, path):
        self.path = Path(path).expanduser().resolve()
        if not self.path.is_file():
            raise FileNotFoundError(f'checkpoint {self.path} not found')
        run = self.path.parent
        self.env = load_yaml(run / 'params' / 'env.yaml')
        self.agent = load_yaml(run / 'params' / 'agent.yaml')
        ck = torch.load(self.path, map_location='cpu', weights_only=False)
        self.iteration = ck.get('iter')
        self.run_name = run.name
        from .student_policy import StudentActor, is_student_run      # noqa: PLC0415  (student_policy imports this)
        if is_student_run(self.agent):
            self.kind, self.actor = 'student', None
            hist = (self.env['observations']['student_history'].get('drone') or {}).get('history_length')
            self.student = StudentActor(self.agent, ck['student_state_dict'], history_steps=hist)
            return
        self.kind, self.student = 'teacher', None
        actor_cfg = self.agent.get('actor', {})
        if actor_cfg.get('class_name', 'MLPModel') != 'MLPModel':
            raise ValueError(f'actor {actor_cfg.get("class_name")} not supported (MLPModel teachers only)')
        if self.agent.get('obs_groups', {}).get('actor') not in (['policy'], ('policy',)):
            raise ValueError(f'actor reads {self.agent.get("obs_groups")}; only the "policy" group is supported')
        self.actor = Actor(ck['actor_state_dict'], actor_cfg.get('activation', 'elu')).eval()

    # -- run settings --
    def policy_terms(self):
        """Observation terms of the actor group in order: list of (name, cfg dict); disabled terms (null) dropped."""
        grp = self.env['observations']['policy']
        skip = {'concatenate_terms', 'concatenate_dim', 'enable_corruption', 'history_length', 'flatten_history_dim'}
        out = []
        for k, v in grp.items():
            if k in skip or v is None or not isinstance(v, dict) or 'func' not in v:
                continue
            for key in ('noise', 'modifiers', 'clip', 'scale'):
                if v.get(key) is not None:
                    raise ValueError(f'policy term {k}: {key} not supported ({v[key]})')
            if v.get('history_length', 0):
                raise ValueError(f'policy term {k}: history not supported')
            out.append((k, v))
        return out

    def action_cfg(self, name):
        return self.env['actions'][name]

    def termination_params(self, name):
        t = self.env['terminations'].get(name)
        return None if t is None else (t.get('params') or {})

    @property
    def step_dt(self):
        return float(self.env['sim']['dt']) * int(self.env['decimation'])

    @property
    def physics_dt(self):
        return float(self.env['sim']['dt'])

    @property
    def episode_length_s(self):
        return float(self.env['episode_length_s'])

    def summary(self):
        names = [k for k, _ in self.policy_terms()]
        net = (f'actor {self.actor.num_obs} -> {self.actor.num_actions}, terms {names}' if self.kind == 'teacher' else
               f'image student {self.student.model_name} {dict(self.student.shapes)} -> {self.student.num_actions}, '
               f'teacher terms {names}')
        return (f'{self.run_name}/{self.path.name} (iteration {self.iteration}): {net}, policy {1 / self.step_dt:.0f} '
                f'Hz, physics {1 / self.physics_dt:.0f} Hz, episode {self.episode_length_s:.0f} s')
