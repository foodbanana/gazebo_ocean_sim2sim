# Copied from drone_grasp_rl src/drone_grasp_rl/tasks/grasp_v2/kinematics.py (commit d516157) by ocean_sim2sim_rl/scripts/import_isaac_rl.py.
# Do not edit: run the script again when the source changes. License of the source: BSD-3-Clause
# (drone_grasp_rl LICENSE, Copyright (c) 2026 foodbanana; the file keeps its own notice below).
# --- copied file below, unchanged ---
# Copyright (c) 2022-2026, The Isaac Lab Project Developers (https://github.com/isaac-sim/IsaacLab/blob/main/CONTRIBUTORS.md).
# All rights reserved.
#
# SPDX-License-Identifier: BSD-3-Clause

"""Batched forward kinematics, Jacobian and damped least squares IK of a serial arm, read from its URDF.

Pure torch (no Isaac Lab): the v2 action term uses it in the simulator, and the real robot's policy loop on the laptop
uses the same code, so the TCP target -> joint target step is identical in both. Frames: everything is in the arm base
link (``link0`` for the RB10), the frame the policy's TCP increments are given in.
"""

from __future__ import annotations

import math
import xml.etree.ElementTree as ET
from pathlib import Path

import torch


def _rpy_matrix(r: float, p: float, y: float) -> torch.Tensor:
    """URDF roll-pitch-yaw rotation, ``R = Rz(y) Ry(p) Rx(r)`` (float64)."""
    cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(y), math.sin(y)
    return torch.tensor(
        [
            [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
            [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
            [-sp, cp * sr, cp * cr],
        ],
        dtype=torch.float64,
    )


def _origin(joint: ET.Element) -> torch.Tensor:
    """4x4 transform parent link -> joint frame (float64)."""
    o = joint.find("origin")
    xyz = [float(v) for v in (o.get("xyz", "0 0 0") if o is not None else "0 0 0").split()]
    rpy = [float(v) for v in (o.get("rpy", "0 0 0") if o is not None else "0 0 0").split()]
    t = torch.eye(4, dtype=torch.float64)
    t[:3, :3] = _rpy_matrix(*rpy)
    t[:3, 3] = torch.tensor(xyz, dtype=torch.float64)
    return t


def axis_angle_to_matrix(axis: torch.Tensor, angle: torch.Tensor) -> torch.Tensor:
    """Rotations (..., 3, 3) about unit ``axis`` (3,) or (..., 3) by ``angle`` (...) [rad] (Rodrigues)."""
    axis = axis.expand(*angle.shape, 3)
    x, y, z = axis.unbind(-1)
    zero = torch.zeros_like(x)
    k = torch.stack([zero, -z, y, z, zero, -x, -y, x, zero], dim=-1).reshape(*angle.shape, 3, 3)
    s, c = torch.sin(angle)[..., None, None], torch.cos(angle)[..., None, None]
    eye = torch.eye(3, dtype=angle.dtype, device=angle.device).expand_as(k)
    return eye + s * k + (1.0 - c) * (k @ k)


def rotation_error(rot_target: torch.Tensor, rot: torch.Tensor) -> torch.Tensor:
    """Rotation vector (..., 3) that turns ``rot`` into ``rot_target`` (both in the same frame, (..., 3, 3)).

    ``log(R_t R^T)`` as axis * angle, exact up to the angle (no small-angle approximation), so the IK converges from
    large orientation errors too.
    """
    r = rot_target @ rot.transpose(-1, -2)
    cos = ((r[..., 0, 0] + r[..., 1, 1] + r[..., 2, 2] - 1.0) * 0.5).clamp(-1.0, 1.0)
    angle = torch.acos(cos)
    v = torch.stack([r[..., 2, 1] - r[..., 1, 2], r[..., 0, 2] - r[..., 2, 0], r[..., 1, 0] - r[..., 0, 1]], dim=-1)
    sin = torch.sin(angle)
    # angle / (2 sin angle) -> 1/2 at 0; near pi the axis comes from the symmetric part
    scale = torch.where(sin.abs() > 1e-6, angle / (2.0 * sin), torch.full_like(angle, 0.5))
    out = v * scale[..., None]
    # near pi the axis comes from the symmetric part (R + I) / 2 = a a^T; computed for all and selected without
    # boolean indexing, which would make the GPU wait on every call
    diag = torch.stack([r[..., 0, 0], r[..., 1, 1], r[..., 2, 2]], dim=-1)
    axis = ((diag + 1.0) * 0.5).clamp(min=0.0).sqrt()
    sym_x = torch.stack([(r[..., 0, 0] + 1.0), r[..., 0, 1] + r[..., 1, 0], r[..., 0, 2] + r[..., 2, 0]], dim=-1)
    axis = axis * torch.where(sym_x >= 0, 1.0, -1.0)  # sign relative to the x component
    axis_pi = torch.nn.functional.normalize(axis, dim=-1) * angle[..., None]
    return torch.where((angle > math.pi - 1e-3)[..., None], axis_pi, out)


class SerialArmKinematics:
    """FK / Jacobian / DLS IK of the revolute chain ``base_link`` -> ``tip_link`` of a URDF.

    The movable joints on the path must be revolute (or continuous); fixed joints are folded into the constant
    transforms. ``joint_names`` gives the column order of ``q`` (it must contain exactly the movable joints).
    """

    def __init__(
        self,
        urdf: str | Path,
        base_link: str,
        tip_link: str,
        joint_names: list[str],
        device: str | torch.device = "cpu",
        dtype: torch.dtype = torch.float32,
    ):
        root = ET.parse(str(urdf)).getroot()
        by_child = {j.find("child").get("link"): j for j in root.findall("joint")}
        path = []
        link = tip_link
        while link != base_link:
            if link not in by_child:
                raise ValueError(f"{tip_link!r} is not below {base_link!r} in {urdf}")
            joint = by_child[link]
            path.append(joint)
            link = joint.find("parent").get("link")
        path.reverse()

        # pre[i]: constant transform from the previous movable joint's frame (after its rotation) to joint i's frame
        pre, axes, names, limits = [], [], [], []
        acc = torch.eye(4, dtype=torch.float64)
        for joint in path:
            acc = acc @ _origin(joint)
            kind = joint.get("type")
            if kind == "fixed":
                continue
            if kind not in ("revolute", "continuous"):
                raise ValueError(f"joint {joint.get('name')!r} is {kind}, only revolute joints are supported")
            pre.append(acc)
            a = joint.find("axis")
            axis = torch.tensor([float(v) for v in (a.get("xyz") if a is not None else "1 0 0").split()])
            axes.append(axis / axis.norm())
            names.append(joint.get("name"))
            lim = joint.find("limit")
            if kind == "revolute" and lim is not None:
                limits.append((float(lim.get("lower")), float(lim.get("upper"))))
            else:
                limits.append((-math.inf, math.inf))
            acc = torch.eye(4, dtype=torch.float64)
        tail = acc  # last movable joint -> tip
        if sorted(names) != sorted(joint_names):
            raise ValueError(f"movable joints on the path {names} do not match joint_names {joint_names}")
        order = [names.index(n) for n in joint_names]  # q column -> chain position
        self.joint_names = list(joint_names)
        self.chain_names = names
        self.device, self.dtype = torch.device(device), dtype
        # index tensors on the device: a Python list index is copied to the GPU on every call
        self._q_to_chain = torch.tensor(order, device=self.device)
        pre_t = torch.stack(pre).to(self.device, dtype)  # (J, 4, 4)
        self._pre_r, self._pre_p = pre_t[:, :3, :3], pre_t[:, :3, 3]
        self._axes = torch.stack(axes).to(self.device, dtype)  # (J, 3)
        tail = tail.to(self.device, dtype)
        self._tail_r, self._tail_p = tail[:3, :3], tail[:3, 3]
        self._eye3 = torch.eye(3, device=self.device, dtype=dtype)
        self._eye6 = torch.eye(6, device=self.device, dtype=dtype)
        self._weights: dict[float, torch.Tensor] = {}
        lo = torch.tensor([limits[names.index(n)][0] for n in joint_names])
        hi = torch.tensor([limits[names.index(n)][1] for n in joint_names])
        self.lower, self.upper = lo.to(self.device, dtype), hi.to(self.device, dtype)
        """URDF position limits in ``joint_names`` order [rad]."""

    @property
    def num_joints(self) -> int:
        return len(self.joint_names)

    def _chain_q(self, q: torch.Tensor) -> torch.Tensor:
        return q.index_select(1, self._q_to_chain)

    def forward(self, q: torch.Tensor) -> tuple[torch.Tensor, torch.Tensor, torch.Tensor, torch.Tensor]:
        """Tip pose and the joint frames for ``q`` (N, J) in ``joint_names`` order.

        Returns tip position (N, 3), tip rotation (N, 3, 3), joint origins (N, J, 3) and joint axes (N, J, 3), all in
        the base link frame (chain order for the joint quantities).
        """
        qc = self._chain_q(q)
        n = q.shape[0]
        rot_q = axis_angle_to_matrix(self._axes, qc)  # (N, J, 3, 3), all joints at once
        rot = self._eye3.expand(n, 3, 3)
        pos = torch.zeros(n, 3, dtype=q.dtype, device=q.device)
        origins, axes = [], []
        for j in range(self._axes.shape[0]):
            pos = pos + rot @ self._pre_p[j]
            rot = rot @ self._pre_r[j]
            origins.append(pos)
            axes.append(rot @ self._axes[j])
            rot = rot @ rot_q[:, j]
        pos = pos + rot @ self._tail_p
        rot = rot @ self._tail_r
        return pos, rot, torch.stack(origins, 1), torch.stack(axes, 1)

    def fk(self, q: torch.Tensor) -> tuple[torch.Tensor, torch.Tensor]:
        """Tip position (N, 3) and rotation (N, 3, 3) in the base link frame."""
        pos, rot, _, _ = self.forward(q)
        return pos, rot

    def jacobian(self, q: torch.Tensor) -> tuple[torch.Tensor, torch.Tensor, torch.Tensor]:
        """Geometric Jacobian (N, 6, J) of the tip [linear; angular] in the base link frame, columns in ``joint_names``
        order, and the tip pose (position, rotation)."""
        pos, rot, origins, axes = self.forward(q)
        lin = torch.linalg.cross(axes, pos[:, None, :] - origins, dim=-1)  # (N, J, 3)
        jac_chain = torch.cat([lin, axes], dim=-1).transpose(1, 2)  # (N, 6, J) in chain order
        jac = torch.empty_like(jac_chain)
        jac.index_copy_(2, self._q_to_chain, jac_chain)
        return jac, pos, rot

    def ik(
        self,
        q: torch.Tensor,
        pos_target: torch.Tensor,
        rot_target: torch.Tensor,
        iterations: int = 3,
        damping: float = 0.05,
        rot_weight: float = 0.3,
        max_step: float = 0.2,
        lower: torch.Tensor | None = None,
        upper: torch.Tensor | None = None,
    ) -> tuple[torch.Tensor, torch.Tensor, torch.Tensor]:
        """Damped least squares IK from ``q`` (N, J) toward the tip pose (``pos_target`` (N, 3), ``rot_target``
        (N, 3, 3)).

        Each iteration ``dq = J^T (J J^T + damping^2 I)^-1 e`` with ``e = [p_t - p; rot_weight * log(R_t R^T)]``
        (``rot_weight`` [m/rad] trades orientation for position near singularities), the step clamped to
        ``max_step`` [rad] per joint and ``q`` to ``[lower, upper]``. Starting from the current configuration it stays
        on the same IK branch. Returns ``q`` and the remaining position [m] and orientation [rad] errors (N,).
        """
        lo = self.lower if lower is None else lower
        hi = self.upper if upper is None else upper
        eye = self._eye6
        w = self._weights.get(rot_weight)
        if w is None:
            w = torch.tensor([1.0, 1.0, 1.0, rot_weight, rot_weight, rot_weight], dtype=self.dtype, device=self.device)
            self._weights[rot_weight] = w
        for _ in range(iterations):
            jac, pos, rot = self.jacobian(q)
            err = torch.cat([pos_target - pos, rotation_error(rot_target, rot)], dim=-1) * w
            jw = jac * w[None, :, None]
            jjt = jw @ jw.transpose(1, 2) + (damping**2) * eye
            dq = (jw.transpose(1, 2) @ torch.linalg.solve(jjt, err.unsqueeze(-1))).squeeze(-1)
            q = torch.maximum(torch.minimum(q + dq.clamp(-max_step, max_step), hi), lo)
        pos, rot = self.fk(q)
        return q, (pos_target - pos).norm(dim=-1), rotation_error(rot_target, rot).norm(dim=-1)
