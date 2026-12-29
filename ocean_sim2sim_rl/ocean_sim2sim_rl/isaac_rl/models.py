# Copied from drone_grasp_rl src/drone_grasp_rl/rl/models.py (commit 6915a16) by ocean_sim2sim_rl/scripts/import_isaac_rl.py.
# Do not edit: run the script again when the source changes. License of the source: BSD-3-Clause
# (drone_grasp_rl LICENSE, Copyright (c) 2026 foodbanana; the file keeps its own notice below).
# --- copied file below, unchanged ---
"""Policy models for RSL-RL 5.5 (``class_name = "drone_grasp_rl.rl.models:<Class>"``): attention-based encoders for the
drone grasp (``docs/attention_grasp_structures.md``).

- :class:`TokenAttentionModel` (structures A, B, G; I with image patch tokens; T, the attention teacher, with
  self-attention over a block's tokens): the 1D *query groups* (arm state) are normalized and projected to
  a query; each *token group* (an observation group of shape (N, T, F), or (N, T * F) reshaped) is encoded token by
  token (a 1D convolution along the token axis that keeps the length, or a linear layer), gets a time coordinate tau,
  and multi-head attention blocks pool groups of tokens with the query (He et al., "Attention-Based Map Encoding for
  Learning Generalized Legged Locomotion", 2025). The MLP head gets [query input, block outputs].
- :class:`BeliefModel` (structure C): per-step encoders, a GRU memory, a gate that mixes the marker reading with the
  memory's estimate (Miki et al. 2022 belief encoder) and auxiliary decoders (drone state, future base motion) that
  :class:`drone_grasp_rl.rl.algorithms.BeliefDistillation` trains with privileged targets.

Both keep the last attention weights / gate values (``last_attention``, ``last_gate``) for the interpretation figures.
"""

from __future__ import annotations

import torch
import torch.nn as nn
from rsl_rl.models.mlp_model import MLPModel
from rsl_rl.modules import RNN, EmpiricalNormalization, HiddenState
from rsl_rl.utils import unpad_trajectories
from tensordict import TensorDict


def _activation(name: str) -> nn.Module:
    return {"elu": nn.ELU(), "relu": nn.ReLU(), "tanh": nn.Tanh(), "gelu": nn.GELU()}[name]


class _TokenEncoder(nn.Module):
    """Tokens (B, T, F) -> features (B, T, d - 1) plus the time coordinate tau -> (B, T, d).

    ``encoder="patch"`` (image patch tokens, structure I): the observation is an image (B, C, H, W) in [0, 1]; a
    strided CNN stem (3 x stride 2 = ``patch`` 8) turns each 8 x 8 pixel patch into features (d - 3) plus its image
    position (u, v in [-1, 1]) and its mean depth (the last channel), so T = (H / 8) x (W / 8) tokens and the
    attention over them is a heat map on the image. No normalizer (the image is already in [0, 1])."""

    def __init__(
        self,
        num_tokens: int,
        features: int,
        d_model: int,
        encoder: str,
        kernel: int,
        tau: list[float] | None,
        image_size: tuple[int, int] | None = None,
        patch: int = 8,
    ):
        super().__init__()
        self.num_tokens, self.features, self.encoder = num_tokens, features, encoder
        if encoder == "patch":
            assert patch == 8, "the CNN stem has three stride-2 layers (8 x 8 pixel patches)"
            h, w = image_size
            assert h % patch == 0 and w % patch == 0 and num_tokens == (h // patch) * (w // patch), (
                f"{num_tokens} tokens do not tile a {h} x {w} image in {patch} x {patch} patches"
            )
            self.grid = (h // patch, w // patch)
            self.patch = patch
            self.net = nn.Sequential(
                nn.Conv2d(features, 32, 5, stride=2, padding=2),
                nn.ELU(),
                nn.Conv2d(32, 64, 3, stride=2, padding=1),
                nn.ELU(),
                nn.Conv2d(64, d_model - 3, 3, stride=2, padding=1),
            )
            v, u = torch.meshgrid(
                torch.linspace(-1.0, 1.0, self.grid[0]), torch.linspace(-1.0, 1.0, self.grid[1]), indexing="ij"
            )
            self.register_buffer("uv", torch.stack([u, v], dim=-1).reshape(1, num_tokens, 2))
            return
        self.normalizer = EmpiricalNormalization(features)
        out = d_model - 1
        if encoder == "conv":  # length-preserving 1D convolution along the token axis (the paper's map CNN)
            pad = kernel // 2
            self.net = nn.Sequential(
                nn.Conv1d(features, 32, kernel, padding=pad),
                nn.ELU(),
                nn.Conv1d(32, out, kernel, padding=pad),
            )
        elif encoder == "linear":
            self.net = nn.Sequential(nn.Linear(features, 64), nn.ELU(), nn.Linear(64, out))
        else:
            raise ValueError(f"unknown token encoder {encoder}")
        assert len(tau) == num_tokens, f"tau has {len(tau)} entries for {num_tokens} tokens"
        self.register_buffer("tau", torch.tensor(tau, dtype=torch.float32).view(1, num_tokens, 1))

    def forward(self, x: torch.Tensor) -> torch.Tensor:
        if self.encoder == "patch":
            b = x.shape[0]
            f = self.net(x).flatten(2).transpose(1, 2)  # (B, T, d - 3), row-major over the patch grid
            depth = nn.functional.avg_pool2d(x[:, -1:], self.patch).flatten(1).unsqueeze(-1)  # (B, T, 1)
            return torch.cat([f, self.uv.expand(b, -1, -1), depth], dim=-1)
        x = x.reshape(x.shape[0], self.num_tokens, self.features)
        x = self.normalizer(x.reshape(-1, self.features)).reshape(x.shape)
        h = self.net(x.transpose(1, 2)).transpose(1, 2) if self.encoder == "conv" else self.net(x)
        return torch.cat([h, self.tau.expand(x.shape[0], -1, -1)], dim=-1)


class _SelfAttentionLayer(nn.Module):
    """Pre-norm transformer layer over a block's tokens (structure T: base and arm time tokens attend to each other
    before the query pools them); keeps the last attention weights averaged over heads, (B, T, T)."""

    def __init__(self, d_model: int, num_heads: int):
        super().__init__()
        self.norm1, self.norm2 = nn.LayerNorm(d_model), nn.LayerNorm(d_model)
        self.mha = nn.MultiheadAttention(d_model, num_heads, batch_first=True)
        self.ffn = nn.Sequential(nn.Linear(d_model, 2 * d_model), nn.ELU(), nn.Linear(2 * d_model, d_model))
        self.last_weights: torch.Tensor | None = None

    def forward(self, x: torch.Tensor) -> torch.Tensor:
        h = self.norm1(x)
        z, w = self.mha(h, h, h, need_weights=True, average_attn_weights=True)
        self.last_weights = w.detach()
        x = x + z
        return x + self.ffn(self.norm2(x))


class TokenAttentionModel(MLPModel):
    """Query (normalized 1D groups) x token groups -> multi-head attention blocks -> MLP head (structures A, B).

    Args (besides :class:`MLPModel`'s):
        query_groups: the 1D observation groups of the query (and of the MLP head input), e.g. ``["att_arm"]``.
        token_groups: per token group name: ``{"tokens": T, "features": F, "encoder": "conv" | "linear",
            "kernel": k, "tau": [T values]}``; the observation is (N, T, F) or (N, T * F).
        attention_blocks: lists of token group names; each block concatenates its groups' tokens and pools them with
            one multi-head attention (query = the projected query input).
        d_model, num_heads: attention width and heads (the paper: 64, 16).
        self_attention: per block, the number of self-attention layers over its tokens before the query pools them
            (structure T; default none), with ``self_attention_heads`` heads.
    """

    def __init__(
        self,
        obs: TensorDict,
        obs_groups: dict[str, list[str]],
        obs_set: str,
        output_dim: int,
        hidden_dims: tuple[int, ...] | list[int] = (256, 128, 64),
        activation: str = "elu",
        obs_normalization: bool = True,
        distribution_cfg: dict | None = None,
        query_groups: list[str] | None = None,
        token_groups: dict | None = None,
        attention_blocks: list[list[str]] | None = None,
        d_model: int = 64,
        num_heads: int = 16,
        self_attention: list[int] | None = None,
        self_attention_heads: int = 4,
    ) -> None:
        self.query_groups = list(query_groups)
        self.token_cfg = dict(token_groups)
        self.blocks = [list(b) for b in attention_blocks]
        self.d_model = d_model
        missing = [g for g in self.query_groups + list(self.token_cfg) if g not in obs_groups[obs_set]]
        assert not missing, f"groups {missing} are not in the {obs_set} observation set {obs_groups[obs_set]}"
        super().__init__(
            obs, obs_groups, obs_set, output_dim, hidden_dims, activation, obs_normalization, distribution_cfg
        )
        self.query = nn.Sequential(nn.Linear(self.obs_dim, d_model), nn.LayerNorm(d_model))
        self.encoders = nn.ModuleDict(
            {
                name: _TokenEncoder(
                    c["tokens"],
                    c["features"],
                    d_model,
                    c["encoder"],
                    c.get("kernel", 3),
                    c.get("tau"),
                    image_size=c.get("image_size"),
                    patch=c.get("patch", 8),
                )
                for name, c in self.token_cfg.items()
            }
        )
        layers = list(self_attention) if self_attention else [0] * len(self.blocks)
        assert len(layers) == len(self.blocks), "self_attention needs one entry per attention block"
        self.self_attentions = nn.ModuleList(
            [nn.Sequential(*[_SelfAttentionLayer(d_model, self_attention_heads) for _ in range(n)]) for n in layers]
        )
        self.token_norms = nn.ModuleList([nn.LayerNorm(d_model) for _ in self.blocks])
        self.attentions = nn.ModuleList(
            [nn.MultiheadAttention(d_model, num_heads, batch_first=True) for _ in self.blocks]
        )
        self.last_attention: list[torch.Tensor] = []
        """Per block, the last forward's attention weights averaged over heads, (N, tokens) (detached)."""

    def _get_obs_dim(self, obs: TensorDict, obs_groups: dict[str, list[str]], obs_set: str) -> tuple[list[str], int]:
        """The MLP-model part (normalizer, query) covers only the 1D query groups."""
        dim = 0
        for group in self.query_groups:
            assert obs[group].dim() == 2, f"query group {group} must be 1D, got {tuple(obs[group].shape)}"
            dim += obs[group].shape[-1]
        return self.query_groups, dim

    def _get_latent_dim(self) -> int:
        return self.obs_dim + self.d_model * len(self.blocks)

    def get_latent(
        self, obs: TensorDict, masks: torch.Tensor | None = None, hidden_state: HiddenState = None
    ) -> torch.Tensor:
        q_in = super().get_latent(obs)  # normalized query groups (N, Dq)
        q = self.query(q_in).unsqueeze(1)  # (N, 1, d)
        outs, weights = [q_in], []
        layers = zip(self.blocks, self.self_attentions, self.token_norms, self.attentions, strict=True)
        for block, sa, norm, mha in layers:
            tokens = norm(sa(torch.cat([self.encoders[g](obs[g]) for g in block], dim=1)))
            z, w = mha(q, tokens, tokens, need_weights=True, average_attn_weights=True)
            outs.append(z.squeeze(1))
            weights.append(w.squeeze(1).detach())
        self.last_attention = weights
        return torch.cat(outs, dim=-1)

    def update_normalization(self, obs: TensorDict) -> None:
        super().update_normalization(obs)
        if self.obs_normalization:
            for name, enc in self.encoders.items():
                if enc.encoder != "patch":
                    enc.normalizer.update(obs[name].reshape(-1, enc.features))

    def as_jit(self) -> nn.Module:
        raise NotImplementedError("TokenAttentionModel has no JIT export yet")

    def as_onnx(self, verbose: bool = False) -> nn.Module:
        raise NotImplementedError("TokenAttentionModel has no ONNX export yet")


class BeliefModel(MLPModel):
    """Per-step encoders -> GRU memory -> gated belief of the drone + future-base latent -> MLP head (structure C).

    Args (besides :class:`MLPModel`'s):
        arm_group, base_group, drone_group: the 1D per-step observation groups (arm state, FK + IMU, marker reading).
        rnn_hidden_dim: GRU width. ``embed_dim``: encoder / belief width.
        aux_drone_dim, aux_future_dim: output sizes of the auxiliary decoders (``aux_out`` after each forward).
    """

    is_recurrent: bool = True

    def __init__(
        self,
        obs: TensorDict,
        obs_groups: dict[str, list[str]],
        obs_set: str,
        output_dim: int,
        hidden_dims: tuple[int, ...] | list[int] = (256, 128, 64),
        activation: str = "elu",
        obs_normalization: bool = True,
        distribution_cfg: dict | None = None,
        arm_group: str = "bel_arm",
        base_group: str = "bel_base",
        drone_group: str = "bel_drone",
        rnn_hidden_dim: int = 256,
        embed_dim: int = 64,
        aux_drone_dim: int = 6,
        aux_future_dim: int = 30,
    ) -> None:
        self.groups = [arm_group, base_group, drone_group]
        self.embed_dim = embed_dim
        missing = [g for g in self.groups if g not in obs_groups[obs_set]]
        assert not missing, f"groups {missing} are not in the {obs_set} observation set"
        self.dims = [obs[g].shape[-1] for g in self.groups]
        super().__init__(
            obs, obs_groups, obs_set, output_dim, hidden_dims, activation, obs_normalization, distribution_cfg
        )
        e = embed_dim

        def enc(i):
            return nn.Sequential(nn.Linear(i, e), nn.ELU(), nn.Linear(e, e))

        self.enc_arm, self.enc_base, self.enc_drone = (enc(d) for d in self.dims)
        self.rnn = RNN(3 * e, rnn_hidden_dim, 1, "gru")
        self.gate = nn.Sequential(nn.Linear(rnn_hidden_dim, e), nn.Sigmoid())
        self.memory_drone = nn.Sequential(nn.Linear(rnn_hidden_dim, e), nn.ELU(), nn.Linear(e, e))
        self.future_latent = nn.Sequential(nn.Linear(rnn_hidden_dim, e), nn.ELU(), nn.Linear(e, e))
        self.dec_drone = nn.Sequential(nn.Linear(e, e), nn.ELU(), nn.Linear(e, aux_drone_dim))
        self.dec_future = nn.Sequential(nn.Linear(e, e), nn.ELU(), nn.Linear(e, aux_future_dim))
        self.aux_out: dict[str, torch.Tensor] = {}
        self.last_gate: torch.Tensor | None = None

    def _get_obs_dim(self, obs: TensorDict, obs_groups: dict[str, list[str]], obs_set: str) -> tuple[list[str], int]:
        return self.groups, sum(obs[g].shape[-1] for g in self.groups)

    def _get_latent_dim(self) -> int:
        return self.dims[0] + 2 * self.embed_dim

    def get_latent(
        self, obs: TensorDict, masks: torch.Tensor | None = None, hidden_state: HiddenState = None
    ) -> torch.Tensor:
        x = super().get_latent(obs)  # normalized [arm, base, drone], (N, D) or padded (T, B, D)
        arm, base, drone = torch.split(x, self.dims, dim=-1)
        e_arm, e_base, e_drone = self.enc_arm(arm), self.enc_base(base), self.enc_drone(drone)
        h = self.rnn(torch.cat([e_arm, e_base, e_drone], dim=-1), masks, hidden_state).squeeze(0)
        if masks is not None:  # batch mode: the RNN output is unpadded, the per-step inputs must match
            arm, e_drone = unpad_trajectories(arm, masks), unpad_trajectories(e_drone, masks)
        g = self.gate(h)
        z_drone = g * e_drone + (1.0 - g) * self.memory_drone(h)
        z_base = self.future_latent(h)
        self.aux_out = {"drone": self.dec_drone(z_drone), "future": self.dec_future(z_base)}
        self.last_gate = g.detach()
        return torch.cat([arm, z_drone, z_base], dim=-1)

    def reset(self, dones: torch.Tensor | None = None, hidden_state: HiddenState = None) -> None:
        self.rnn.reset(dones, hidden_state)

    def get_hidden_state(self) -> HiddenState:
        return self.rnn.hidden_state  # type: ignore

    def detach_hidden_state(self, dones: torch.Tensor | None = None) -> None:
        self.rnn.detach_hidden_state(dones)

    def as_jit(self) -> nn.Module:
        raise NotImplementedError("BeliefModel has no JIT export yet")

    def as_onnx(self, verbose: bool = False) -> nn.Module:
        raise NotImplementedError("BeliefModel has no ONNX export yet")
