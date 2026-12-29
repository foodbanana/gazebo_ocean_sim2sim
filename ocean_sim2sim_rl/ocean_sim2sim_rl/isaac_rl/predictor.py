# Copied from drone_grasp_rl src/drone_grasp_rl/tasks/grasp_v2/mdp/predictor.py (commit 23f8db5) by ocean_sim2sim_rl/scripts/import_isaac_rl.py.
# Do not edit: run the script again when the source changes. License of the source: BSD-3-Clause
# (drone_grasp_rl LICENSE, Copyright (c) 2026 foodbanana; the file keeps its own notice below).
# --- copied file below, unchanged ---
# Copyright (c) 2022-2026, The Isaac Lab Project Developers (https://github.com/isaac-sim/IsaacLab/blob/main/CONTRIBUTORS.md).
# All rights reserved.
#
# SPDX-License-Identifier: BSD-3-Clause

"""v2 base predictor slot, default model: online autoregression (design tex, "베이스 예측기 슬롯").

Predicting the base well is not a contribution of the work, so the predictor sits in a swappable slot; the default
needs no training. :class:`OnlineAR` keeps, per series (one channel of one env), samples at the policy rate and refits
an AR(``order``) model with an intercept every call, by ridge least squares on ``window`` samples ``stride`` policy
steps apart (the predictor interval ``dt * stride``), all series in one batch. It then rolls the model forward. A sum of
``K`` sines plus an offset is exactly an AR(2K) with intercept; measurement noise needs a higher order. Refitting
every call adapts to a motion spectrum that differs between simulation and the real platform (Woolfrey et al. 2021).

:func:`at_offsets` reads the predicted sequence at fractional steps (the newest sample is ``lag`` old, the policy wants
times that are not multiples of the interval). The decomposed prediction (design (B)) combines the base forecast with
the drone's world position held: see the predictor observation term.
"""

from __future__ import annotations

import torch


class OnlineAR:
    """Batched online AR(``order``) + intercept per series (module docstring).

    Args:
        num_series: Number of independent series (envs x channels).
        order: AR order ``p``.
        window: Samples used in each fit (at the predictor interval); needs ``window > order + 1``.
        stride: Policy steps between two samples of the fit.
        ridge: Ridge weight relative to the mean diagonal of the normal matrix (scale free).
        device: Torch device.
        clamp: If set, every rolled-forward step is clamped to the fit window's range widened by ``clamp`` times its
            span on each side, inside the recursion. A fitted AR(20) rolled 17 steps ahead can be unstable: on the
            training motion 0.1 % of the predictor slot's env-steps reached |x| > 5 (base roll and pitch at
            tau = 1.25-1.5 s up to 50 rad, C4) while a sum of sines stays inside its range.
    """

    def __init__(
        self,
        num_series: int,
        order: int,
        window: int,
        stride: int,
        ridge: float = 1e-4,
        device="cpu",
        clamp: float | None = None,
    ):
        if window <= order + 1:
            raise ValueError(f"window ({window}) must exceed order + 1 ({order + 1})")
        self.order, self.window, self.stride, self.ridge = order, window, stride, ridge
        self.clamp = clamp
        self.length = (window - 1) * stride + 1  # policy-rate samples kept
        self.buf = torch.zeros(num_series, self.length, device=device)  # oldest -> newest
        self._eye = torch.eye(order + 1, device=device)

    def reset(self, ids: torch.Tensor, history: torch.Tensor) -> None:
        """Set the history of series ``ids`` (n,) to ``history`` (n, length), oldest first."""
        self.buf[ids] = history

    def push(self, x: torch.Tensor) -> None:
        """Append one policy-rate sample (num_series,)."""
        self.buf = torch.cat([self.buf[:, 1:], x[:, None]], dim=1)

    def samples(self) -> torch.Tensor:
        """The fit's samples at the predictor interval, oldest first, (num_series, window)."""
        return self.buf[:, :: self.stride]

    def predict(self, steps: int) -> torch.Tensor:
        """Refit and predict ``steps`` intervals ahead of the newest sample: (num_series, steps + 1), column 0 the
        newest sample itself."""
        y = self.samples()
        p = self.order
        # rows: [1, y_{t-1}, ..., y_{t-p}] -> y_t for t = p .. window - 1
        lags = torch.stack([y[:, p - k : y.shape[1] - k] for k in range(1, p + 1)], dim=-1)  # (S, W - p, p)
        x = torch.cat([torch.ones_like(lags[..., :1]), lags], dim=-1)
        target = y[:, p:]
        a = x.transpose(1, 2) @ x
        lam = self.ridge * a.diagonal(dim1=1, dim2=2).mean(-1).clamp(min=1e-12)
        coef = torch.linalg.solve(a + lam[:, None, None] * self._eye, (x.transpose(1, 2) @ target[..., None]))[..., 0]
        hist = y[:, -p:].flip(-1)  # newest first
        out = [y[:, -1]]
        if self.clamp is not None:
            lo, hi = y.min(-1).values, y.max(-1).values
            margin = self.clamp * (hi - lo)
            lo, hi = lo - margin, hi + margin
        for _ in range(steps):
            nxt = coef[:, 0] + (coef[:, 1:] * hist).sum(-1)
            if self.clamp is not None:
                nxt = torch.minimum(torch.maximum(nxt, lo), hi)
            out.append(nxt)
            hist = torch.cat([nxt[:, None], hist[:, :-1]], dim=-1)
        return torch.stack(out, dim=-1)


def at_offsets(seq: torch.Tensor, offsets: torch.Tensor) -> torch.Tensor:
    """Linear read of ``seq`` (S, K + 1) at fractional indices ``offsets`` (J,) in [0, K]: (S, J)."""
    k = seq.shape[1] - 1
    o = offsets.clamp(0.0, float(k))
    i0 = o.floor().long().clamp(max=k - 1)
    f = o - i0
    return seq[:, i0] * (1.0 - f) + seq[:, i0 + 1] * f
