# Copied from drone_grasp_rl src/drone_grasp_rl/rl/student_models.py (commit a06f3e2) by ocean_sim2sim_rl/scripts/import_isaac_rl.py.
# Do not edit: run the script again when the source changes. License of the source: BSD-3-Clause
# (drone_grasp_rl LICENSE, Copyright (c) 2026 foodbanana; the file keeps its own notice below).
# --- copied file below, unchanged ---
"""v2 student models for RSL-RL 5.5 (``class_name = "drone_grasp_rl.rl.student_models:StudentModel"``).

One class for the gate 2 candidates (design: "모든 후보에서 CNN, query 입력, 이력 요약, 출력 크기, 학습 예산을
똑같이"), built on :class:`drone_grasp_rl.rl.models.TokenAttentionModel` (normalized 1D query groups, token groups
with their encoders, one block per list of token groups, MLP head on [query input, block outputs]):

- History summary (all candidates): the ``history_group`` observation (N, T, F), the last T steps of the arm, base
  and drone readings with the marker's valid flag and age, is normalized per feature and summarized by a 1D CNN
  along time; the summary joins the query input (it shapes the query and goes to the head).
- ``block_modes`` per block: ``"attn"`` (the query attends to the block's tokens, candidates 1, 2, 3) or ``"pool"``
  (the tokens' mean through a linear layer, no query: candidate 7, CNN + MLP with the same image stem).
- ``gru_groups`` (candidate 2-R, Ma et al. 2022): a GRU runs over [query groups, history summary, these groups] at
  every step and its hidden state joins the query input instead of the raw groups. Distillation only for now (the
  RSL-RL distillation update steps through time without padded batches; PPO fine-tuning would need the unpadding).
- :class:`FrameAttentionModel` (candidate 9, DQ-Net style) and :class:`CnnGruModel` (candidate 7-R, DextrAH-G style):
  recurrent variants of candidate 7's pooled image block.
- ``aux_block`` (image auxiliary loss, design countermeasure to shortcut learning): a decoder reads that block's
  tokens through its own attention pooling (a learned score per token, independent of the query and so of the marker
  estimate) and predicts ``aux_dim`` values (the drone center in the camera frame); the output is kept in
  ``aux_out`` for :class:`drone_grasp_rl.rl.algorithms.AuxDistillation`. The policy output does not depend on it.
"""

from __future__ import annotations

import torch
import torch.nn as nn
from rsl_rl.models.mlp_model import MLPModel
from rsl_rl.modules import RNN, EmpiricalNormalization, HiddenState
from tensordict import TensorDict

from .models import TokenAttentionModel


class _HistoryEncoder(nn.Module):
    """(B, T, F) -> per-feature normalization -> Conv1d(F, 32, 3) ELU Conv1d(32, 32, 3, stride 2) ELU -> Linear."""

    def __init__(self, steps: int, features: int, out_dim: int):
        super().__init__()
        self.steps, self.features = steps, features
        self.normalizer = EmpiricalNormalization(features)
        self.net = nn.Sequential(
            nn.Conv1d(features, 32, 3, padding=1),
            nn.ELU(),
            nn.Conv1d(32, 32, 3, stride=2, padding=1),
            nn.ELU(),
        )
        self.out = nn.Sequential(nn.Linear(32 * ((steps + 1) // 2), out_dim), nn.ELU())

    def forward(self, x: torch.Tensor) -> torch.Tensor:
        b = x.shape[0]
        x = self.normalizer(x.reshape(-1, self.features)).reshape(b, self.steps, self.features)
        return self.out(self.net(x.transpose(1, 2)).flatten(1))


class StudentModel(TokenAttentionModel):
    """See the module docstring.

    Args (besides :class:`TokenAttentionModel`'s):
        history_group: (N, T, F) observation group of the history summary, or None.
        history_dim: width of the summary.
        block_modes: per attention block, ``"attn"`` or ``"pool"`` (default all ``"attn"``).
        gru_groups: 1D groups filtered by the GRU (candidate 2-R), or None.
        gru_hidden: GRU width.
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
        num_heads: int = 8,
        history_group: str | None = None,
        history_dim: int = 64,
        block_modes: list[str] | None = None,
        gru_groups: list[str] | None = None,
        gru_hidden: int = 64,
        history_zero_init: bool = False,
        aux_block: int | None = None,
        aux_dim: int = 3,
    ) -> None:
        self.history_group = history_group
        self.history_dim = history_dim if history_group else 0
        self.gru_groups = list(gru_groups or [])
        self.gru_hidden = gru_hidden if self.gru_groups else 0
        self.is_recurrent = bool(self.gru_groups)
        for g in ([history_group] if history_group else []) + self.gru_groups:
            assert g in obs_groups[obs_set], f"group {g} is not in the {obs_set} observation set {obs_groups[obs_set]}"
        super().__init__(
            obs,
            obs_groups,
            obs_set,
            output_dim,
            hidden_dims,
            activation,
            obs_normalization,
            distribution_cfg,
            query_groups=query_groups,
            token_groups=token_groups,
            attention_blocks=attention_blocks,
            d_model=d_model,
            num_heads=num_heads,
        )
        self.block_modes = list(block_modes or ["attn"] * len(self.blocks))
        assert len(self.block_modes) == len(self.blocks) and set(self.block_modes) <= {"attn", "pool"}
        self.pools = nn.ModuleList(
            [nn.Linear(d_model, d_model) if m == "pool" else nn.Identity() for m in self.block_modes]
        )
        if history_group:
            h = obs[history_group]
            assert h.dim() == 3, f"history group {history_group} must be (N, T, F), got {tuple(h.shape)}"
            self.history = _HistoryEncoder(h.shape[1], h.shape[2], history_dim)
            if history_zero_init:  # the summary starts at zero (a new input that first changes nothing), then learns
                nn.init.zeros_(self.history.out[0].weight)
                nn.init.zeros_(self.history.out[0].bias)
        if self.gru_groups:
            self.gru_dims = [obs[g].shape[-1] for g in self.gru_groups]
            self.gru_normalizer = EmpiricalNormalization(sum(self.gru_dims))
            self.rnn = RNN(self.obs_dim + self.history_dim + sum(self.gru_dims), gru_hidden, 1, "gru")
        q_dim = self.obs_dim + self.history_dim + self.gru_hidden
        self.query = nn.Sequential(nn.Linear(q_dim, d_model), nn.LayerNorm(d_model))
        self.aux_block = aux_block
        self.aux_out: torch.Tensor | None = None
        if aux_block is not None:
            assert 0 <= aux_block < len(self.blocks), f"aux_block {aux_block} for {len(self.blocks)} blocks"
            self.aux_score = nn.Linear(d_model, 1)
            self.aux_head = nn.Sequential(nn.Linear(d_model, 64), nn.ELU(), nn.Linear(64, aux_dim))

    def _get_latent_dim(self) -> int:
        return self.obs_dim + self.history_dim + self.gru_hidden + self.d_model * len(self.blocks)

    def get_latent(
        self, obs: TensorDict, masks: torch.Tensor | None = None, hidden_state: HiddenState = None
    ) -> torch.Tensor:
        if masks is not None:
            raise NotImplementedError("StudentModel: padded (recurrent PPO) batches are not supported yet")
        q_in = MLPModel.get_latent(self, obs)  # normalized query groups (N, Dq)
        parts = [q_in]
        if self.history_group:
            parts.append(self.history(obs[self.history_group]))
        if self.gru_groups:
            g = self.gru_normalizer(torch.cat([obs[k] for k in self.gru_groups], dim=-1))
            parts.append(self.rnn(torch.cat(parts + [g], dim=-1), None, hidden_state).squeeze(0))
        qi = torch.cat(parts, dim=-1)
        q = self.query(qi).unsqueeze(1)
        outs, weights = [qi], []
        layers = zip(
            self.blocks,
            self.self_attentions,
            self.token_norms,
            self.attentions,
            self.block_modes,
            self.pools,
            strict=True,
        )
        for i, (block, sa, norm, mha, mode, pool) in enumerate(layers):
            tokens = norm(sa(torch.cat([self.encoders[k](obs[k]) for k in block], dim=1)))
            if i == self.aux_block:
                a = torch.softmax(self.aux_score(tokens), dim=1)  # (N, T, 1)
                self.aux_out = self.aux_head((a * tokens).sum(dim=1))
            if mode == "attn":
                z, w = mha(q, tokens, tokens, need_weights=True, average_attn_weights=True)
                outs.append(z.squeeze(1))
                weights.append(w.squeeze(1).detach())
            else:
                outs.append(pool(tokens.mean(dim=1)))
        self.last_attention = weights
        return torch.cat(outs, dim=-1)

    def update_normalization(self, obs: TensorDict) -> None:
        super().update_normalization(obs)
        if self.obs_normalization:
            if self.history_group:
                self.history.normalizer.update(obs[self.history_group].reshape(-1, self.history.features))
            if self.gru_groups:
                self.gru_normalizer.update(torch.cat([obs[k] for k in self.gru_groups], dim=-1))

    def reset(self, dones: torch.Tensor | None = None, hidden_state: HiddenState = None) -> None:
        if self.gru_groups:
            self.rnn.reset(dones, hidden_state)

    def get_hidden_state(self) -> HiddenState:
        return self.rnn.hidden_state if self.gru_groups else None  # type: ignore

    def detach_hidden_state(self, dones: torch.Tensor | None = None) -> None:
        if self.gru_groups:
            self.rnn.detach_hidden_state(dones)


class FrameAttentionModel(StudentModel):
    """Candidate 9 (DQ-Net style, Liang et al. 2026): per frame, the image stem's pooled vector plus a token of the
    query input; a self-attention layer over the last ``frames`` such tokens (with a learned time embedding, padded
    steps masked after a reset) and their mean go to the head in place of the image block's output. The past tokens
    are the recurrent state (no stored image history: the rollout keeps one image per step), so the distillation
    update trains through ``gradient_length`` steps. Use with ``attention_blocks=[["student_image"]]`` and
    ``block_modes=["pool"]``."""

    def __init__(self, *args, frames: int = 8, frame_heads: int = 4, **kwargs) -> None:
        super().__init__(*args, **kwargs)
        assert self.block_modes == ["pool"], "FrameAttentionModel expects one pooled image block"
        self.is_recurrent = True
        d = self.d_model
        self.frames = frames
        q_dim = self.obs_dim + self.history_dim + self.gru_hidden
        self.state_token = nn.Linear(q_dim, d)
        self.time_embed = nn.Parameter(torch.zeros(1, frames, d))
        self.norm1, self.norm2 = nn.LayerNorm(d), nn.LayerNorm(d)
        self.frame_attn = nn.MultiheadAttention(d, frame_heads, batch_first=True)
        self.ffn = nn.Sequential(nn.Linear(d, 2 * d), nn.ELU(), nn.Linear(2 * d, d))
        self.buf: torch.Tensor | None = None  # (N, K, d) past tokens, oldest first
        self.valid: torch.Tensor | None = None  # (N, K) bool
        self.last_frame_attention: torch.Tensor | None = None

    def _ensure(self, n: int, ref: torch.Tensor) -> None:
        if self.buf is None or self.buf.shape[0] != n:
            self.buf = torch.zeros(n, self.frames, self.d_model, device=ref.device, dtype=ref.dtype)
            self.valid = torch.zeros(n, self.frames, dtype=torch.bool, device=ref.device)

    def get_latent(
        self, obs: TensorDict, masks: torch.Tensor | None = None, hidden_state: HiddenState = None
    ) -> torch.Tensor:
        lat = super().get_latent(obs, masks, hidden_state)  # [query input ; pooled frame vector]
        d = self.d_model
        qi, f = lat[:, :-d], lat[:, -d:]
        tok = f + self.state_token(qi)
        self._ensure(tok.shape[0], tok)
        buf = torch.cat([self.buf[:, 1:], tok[:, None]], dim=1)
        valid = torch.cat([self.valid[:, 1:], torch.ones_like(self.valid[:, :1])], dim=1)
        x = buf + self.time_embed
        h = self.norm1(x)
        a, w = self.frame_attn(h, h, h, key_padding_mask=~valid, need_weights=True, average_attn_weights=True)
        x = x + a
        x = x + self.ffn(self.norm2(x))
        vm = valid.unsqueeze(-1).to(x.dtype)
        z = (x * vm).sum(dim=1) / vm.sum(dim=1).clamp(min=1.0)
        self.buf, self.valid = buf, valid
        self.last_frame_attention = w[:, -1].detach()
        return torch.cat([qi, z], dim=-1)

    def reset(self, dones: torch.Tensor | None = None, hidden_state: HiddenState = None) -> None:
        super().reset(dones, hidden_state)
        if hidden_state is not None and isinstance(hidden_state, tuple) and len(hidden_state) == 2:
            self.buf, self.valid = hidden_state
        elif dones is None:
            self.buf, self.valid = None, None
        elif self.buf is not None:
            m = dones.bool().view(-1)
            self.buf = torch.where(m[:, None, None], torch.zeros_like(self.buf), self.buf)
            self.valid = self.valid & ~m[:, None]

    def get_hidden_state(self) -> HiddenState:
        return None if self.buf is None else (self.buf, self.valid)  # type: ignore

    def detach_hidden_state(self, dones: torch.Tensor | None = None) -> None:
        super().detach_hidden_state(dones)
        if self.buf is not None:
            if dones is None:
                self.buf = self.buf.detach()
            else:
                m = dones.bool().view(-1)
                self.buf = torch.where(m[:, None, None], self.buf.detach(), self.buf)


class CnnGruModel(StudentModel):
    """Candidate 7-R (DextrAH-G style, Lum et al. 2024): candidate 7's pooled image vector is concatenated with the
    query input (the ``student`` group and the history summary) and a GRU runs over that concatenation every step; the
    head gets [query input, GRU state], so the image reaches the head only through the recurrence. The GRU width
    defaults to the image vector's (64), so the head's input size is candidate 7's. Use with
    ``attention_blocks=[["student_image"]]``, ``block_modes=["pool"]`` and no ``gru_groups``; trained through
    ``gradient_length`` steps like 2-R."""

    def __init__(self, *args, rnn_hidden: int = 64, **kwargs) -> None:
        self.rnn_hidden = rnn_hidden  # read by _get_latent_dim inside the base constructor
        super().__init__(*args, **kwargs)
        assert self.block_modes == ["pool"] and not self.gru_groups, "CnnGruModel expects one pooled image block"
        self.is_recurrent = True
        self.image_rnn = RNN(self.obs_dim + self.history_dim + self.d_model, rnn_hidden, 1, "gru")

    def _get_latent_dim(self) -> int:
        return self.obs_dim + self.history_dim + self.rnn_hidden

    def get_latent(
        self, obs: TensorDict, masks: torch.Tensor | None = None, hidden_state: HiddenState = None
    ) -> torch.Tensor:
        lat = super().get_latent(obs, masks, hidden_state)  # [query input ; pooled image vector]
        h = self.image_rnn(lat, None, hidden_state).squeeze(0)
        return torch.cat([lat[:, : -self.d_model], h], dim=-1)

    def reset(self, dones: torch.Tensor | None = None, hidden_state: HiddenState = None) -> None:
        self.image_rnn.reset(dones, hidden_state)

    def get_hidden_state(self) -> HiddenState:
        return self.image_rnn.hidden_state  # type: ignore

    def detach_hidden_state(self, dones: torch.Tensor | None = None) -> None:
        self.image_rnn.detach_hidden_state(dones)
