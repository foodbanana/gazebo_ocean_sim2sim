"""Action side of the drone_grasp_rl v2 policy for one Gazebo arm (batch size 1).

Sources (drone_grasp_rl, branch feat/grasp-task): ``tasks/grasp_v2/mdp/actions.py`` ``TcpIncrementAction``
(``process_actions`` = policy step: yaw rule layer, Cartesian safety, IK; ``apply_actions`` = physics step: option (a)
stabilization and the joint ramp) and ``GripperCloseAction`` (latched close below the threshold, profiled closing).
Line by line as there; the Isaac articulation reads become arguments: the measured joints, the base pose (world) and
the drone pose (world) come from the caller (the Gazebo node or a test).

Kinematics: :class:`.isaac_kinematics.SerialArmKinematics`, the drone_grasp_rl file itself (copied by
``scripts/import_isaac_rl.py``) on the arm chain of the Gazebo robot description.
"""
import math
import os
import tempfile

import torch

from . import rot
from .isaac_kinematics import SerialArmKinematics

TCP_ACTION_DEFAULTS = dict(
    max_step=0.015, workspace_lower=(0.30, -0.45, 0.40), workspace_upper=(0.90, 0.45, 1.00), leash=0.05,
    leash_mode='pull', ik_seed='cmd', joint_vel_limit=1.5, joint_acc_limit=6.0, joint_limit_margin=0.05,
    joint_ranges=None, ik_iterations=3, ik_damping=0.05, ik_rot_weight=0.3, prop_keepout_radius=0.0, prop_hubs=(),
    stabilize=False, stabilize_delay=0.0167, stabilize_ik_iterations=1, stabilize_l2_imu=True, yaw_follow=False,
    yaw_rate=1.0)
"""``TcpIncrementActionCfg`` defaults; the run's env.yaml ``actions.arm_action`` overrides them."""


def kinematics(urdf, base_link, tip_link, joint_names):
    """:class:`SerialArmKinematics` from a URDF path or the URDF text (the robot description topic): the drone_grasp_rl
    class parses a file, so the text goes through a temporary file."""
    if not str(urdf).lstrip().startswith('<'):
        return SerialArmKinematics(urdf, base_link, tip_link, joint_names)
    fd, path = tempfile.mkstemp(suffix='.urdf')
    try:
        with os.fdopen(fd, 'w') as f:
            f.write(urdf)
        return SerialArmKinematics(path, base_link, tip_link, joint_names)
    finally:
        os.remove(path)


class TcpIncrement:
    """TCP position increment in the arm base frame -> Cartesian safety -> IK -> joint ramp (actions.TcpIncrementAction).

    Policy step :meth:`process` (action (1, 3)), physics step :meth:`apply` (returns the joint position and velocity
    commands). With ``stabilize`` the target is held in the rest frame; the base pose in the rest frame comes from
    :meth:`push_base_pose` once per physics step (true pose; the class keeps ``stabilize_delay`` of them) and the L2
    flag / IMU heave and yaw from the base measurement (:meth:`set_base_measurement`)."""

    def __init__(self, cfg, urdf, physics_dt, step_dt, base_link='link0', tip_link='rh_p12_rn_tcp'):
        c = dict(TCP_ACTION_DEFAULTS)
        c.update({k: v for k, v in cfg.items() if k in TCP_ACTION_DEFAULTS})
        self.cfg = c
        names = list(cfg['joint_names'])
        self.joint_names = names
        self.kin = kinematics(urdf, base_link, tip_link, names)
        lower = self.kin.lower + c['joint_limit_margin']
        upper = self.kin.upper - c['joint_limit_margin']
        for name, (lo, hi) in (c['joint_ranges'] or {}).items():
            i = names.index(name)
            lower[i], upper[i] = max(float(lower[i]), lo), min(float(upper[i]), hi)
        self._lower, self._upper = lower, upper
        self._v_max = self._per_joint(c['joint_vel_limit'])
        self._a_max = self._per_joint(c['joint_acc_limit'])
        self._ws_lo = torch.tensor(c['workspace_lower'], dtype=torch.float32)
        self._ws_hi = torch.tensor(c['workspace_upper'], dtype=torch.float32)
        self._hubs = torch.tensor(c['prop_hubs'], dtype=torch.float32) if c['prop_keepout_radius'] > 0 else None
        self._dt, self._step_dt = physics_dt, step_dt
        self._delay_steps = max(0, round(c['stabilize_delay'] / physics_dt))
        self.base = None  # base measurement (L2 flag, IMU heave / yaw)

    def _per_joint(self, value):
        if isinstance(value, (int, float)):
            return torch.full((self.kin.num_joints,), float(value))
        return torch.tensor([float(value[n]) for n in self.joint_names])

    def set_base_measurement(self, base):
        """The :class:`.measure.BaseMeasurement` of the policy input (its level decides the stabilization)."""
        self.base = base

    # -- reset ------------------------------------------------------------------------------------------------
    def reset(self, q, base_in_rest=None):
        """New episode at the measured joints ``q`` (1, J). ``base_in_rest``: the base pose in the rest frame now
        ((1, 3), (1, 4)) for the stabilization (Isaac: the warm-start pose of the base motion)."""
        q = torch.as_tensor(q, dtype=torch.float32).reshape(1, -1)
        pos, rotm = self.kin.fk(q)
        self.q_cmd, self.q_goal, self.qd_cmd = q.clone(), q.clone(), torch.zeros_like(q)
        self.pos_target, self.rot_target, self.rot_start = pos, rotm, rotm.clone()
        self.yaw_cmd = torch.zeros(1)
        self.raw = torch.zeros(1, 3)
        self.cartesian_clip = torch.zeros(1)
        self.exec_action = torch.zeros(1, 3)
        self.joint_lag = torch.zeros(1)
        self.ik_error = torch.zeros(1)
        self._since_policy = 0.0
        if self.cfg['stabilize']:
            t, q_rel = base_in_rest if base_in_rest is not None else (torch.zeros(1, 3), torch.tensor([[0., 0., 0., 1.]]))
            pose = torch.cat([t, q_rel], dim=-1)
            self._pose_buf = pose[:, None].repeat(1, self._delay_steps + 1, 1)  # poses in the rest frame
            if self._l2():
                roll, pitch, _ = rot.euler_xyz_from_quat(q_rel)
                q_rel = rot.quat_from_euler_xyz(roll, pitch, torch.zeros_like(roll))
                t = torch.zeros_like(t)
            r_rel = rot.matrix_from_quat(q_rel)
            self.pos_target_s = (r_rel @ pos[..., None]).squeeze(-1) + t
            self.rot_target_s = r_rel @ rotm
            self._anchor = True

    # -- frames -----------------------------------------------------------------------------------------------
    def tcp_pose_b(self, q):
        return self.kin.fk(torch.as_tensor(q, dtype=torch.float32).reshape(1, -1))

    def _l2(self):
        return self.base is not None and bool(self.base.l2[0])

    def _l2_imu(self):
        return self.cfg['stabilize_l2_imu'] and self._l2() and self.base.l2_imu

    def push_base_pose(self, t_rest, q_rest):
        """True base pose in the rest frame at this physics step ((1, 3), (1, 4)), before :meth:`apply`."""
        pose = torch.cat([t_rest, q_rest], dim=-1)
        self._pose_buf = torch.cat([self._pose_buf[:, 1:], pose[:, None]], dim=1)

    def _base_in_rest(self):
        """actions._base_in_rest: delayed base pose in the rest frame (L2: tilt + IMU heave / yaw)."""
        pose = self._pose_buf[:, 0]
        q_rel, t = pose[:, 3:7], pose[:, :3]
        if self._l2():
            roll, pitch, _ = rot.euler_xyz_from_quat(q_rel)
            yaw2, t2 = torch.zeros_like(roll), torch.zeros_like(t)
            if self._l2_imu():
                yaw2 = self.base.l2_est[:, 1]
                t2[:, 2] = self.base.l2_est[:, 0] + self.base.l2_vz * self._since_policy
            q_rel, t = rot.quat_from_euler_xyz(roll, pitch, yaw2), t2
        return t, rot.matrix_from_quat(q_rel)

    def _reanchor(self):
        """actions._reanchor: L2 with the IMU estimates re-anchors the held target at the first policy step."""
        anchor, self._anchor = self._anchor, False
        if not (anchor and self._l2_imu()):
            return
        t, r = self._base_in_rest()
        self.pos_target_s = (r @ self.pos_target[..., None])[..., 0] + t
        self.rot_target_s = r @ self.rot_target

    # -- yaw rule layer ---------------------------------------------------------------------------------------
    @staticmethod
    def drone_yaw_estimate(drone_out):
        """Drone yaw estimate relative to the base [rad] mod 180 deg from the drone estimate (sin 2psi, cos 2psi)."""
        return 0.5 * torch.atan2(drone_out[:, -2], drone_out[:, -1])

    def yaw_error(self, q, drone_out):
        """actions.yaw_error: drone yaw estimate minus the measured TCP yaw since the reset, wrapped to (-90, 90]."""
        _, r = self.tcp_pose_b(q)
        r = r @ self.rot_start.transpose(1, 2)
        d = self.drone_yaw_estimate(drone_out) - torch.atan2(r[:, 1, 0], r[:, 0, 0])
        return d - math.pi * torch.round(d / math.pi)

    def _follow_yaw(self, drone_out, closing):
        psi = self.drone_yaw_estimate(drone_out)
        d = psi - self.yaw_cmd
        d = d - math.pi * torch.round(d / math.pi)
        step = self.cfg['yaw_rate'] * self._step_dt
        d = torch.where(torch.tensor([bool(closing)]), 0.0, d.clamp(-step, step))
        self.yaw_cmd = self.yaw_cmd + d
        c, s = torch.cos(d), torch.sin(d)
        rz = torch.zeros(1, 3, 3)
        rz[:, 0, 0], rz[:, 0, 1], rz[:, 1, 0], rz[:, 1, 1], rz[:, 2, 2] = c, -s, s, c, 1.0
        if self.cfg['stabilize']:
            self.rot_target_s = rz @ self.rot_target_s
        else:
            self.rot_target = rz @ self.rot_target

    # -- policy step ------------------------------------------------------------------------------------------
    def process(self, action, q_meas, drone_out, closing, hubs_b=None):
        """actions.process_actions. ``action`` (1, 3) raw policy output; ``q_meas`` measured joints; ``drone_out``
        the policy's drone estimate (yaw rule layer); ``closing`` the gripper's latched close (before this step's
        gripper action, as the Isaac action manager processes the arm term first); ``hubs_b`` propeller hubs in the
        base frame (1, H, 3) for the keep-out (Isaac: the true drone pose)."""
        c = self.cfg
        a = torch.as_tensor(action, dtype=torch.float32).reshape(1, 3)
        self.raw = a.clone()
        a = a.clamp(-1.0, 1.0)
        if c['stabilize']:
            self._since_policy = 0.0
            self._reanchor()
        if c['yaw_follow']:
            self._follow_yaw(drone_out, closing)
        if c['stabilize']:
            t, r = self._base_in_rest()
            r_t = r.transpose(1, 2)
            self.pos_target = (r_t @ (self.pos_target_s - t)[..., None])[..., 0]
            rot_tgt = r_t @ self.rot_target_s
        else:
            rot_tgt = self.rot_target
        req = self.pos_target + a * c['max_step']
        p = torch.maximum(torch.minimum(req, self._ws_hi), self._ws_lo)
        if self._hubs is not None and hubs_b is not None:
            for k in range(hubs_b.shape[1]):
                d = p - hubs_b[:, k]
                dist = d.norm(dim=-1, keepdim=True).clamp(min=1e-6)
                inside = dist < c['prop_keepout_radius']
                p = torch.where(inside, hubs_b[:, k] + d / dist * c['prop_keepout_radius'], p)
        tcp, _ = self.tcp_pose_b(q_meas)
        off = p - tcp
        dist = off.norm(dim=-1, keepdim=True).clamp(min=1e-9)
        if c['leash_mode'] == 'cap':
            d_old = (self.pos_target - tcp).norm(dim=-1, keepdim=True)
            p = tcp + off * (torch.maximum(d_old, torch.full_like(d_old, c['leash'])) / dist).clamp(max=1.0)
        else:
            p = tcp + off * (c['leash'] / dist).clamp(max=1.0)
        self.cartesian_clip = (req - p).norm(dim=-1)
        self.exec_action = (p - self.pos_target) / c['max_step']
        self.pos_target = p
        if c['stabilize']:
            self.pos_target_s = (r @ p[..., None])[..., 0] + t
        q, ep, _ = self.kin.ik(self.q_goal if c['ik_seed'] == 'goal' else self.q_cmd, p, rot_tgt,
                               iterations=c['ik_iterations'], damping=c['ik_damping'], rot_weight=c['ik_rot_weight'],
                               lower=self._lower, upper=self._upper)
        self.q_goal = q
        self.ik_error = ep

    # -- physics step -----------------------------------------------------------------------------------------
    def apply(self):
        """actions.apply_actions after :meth:`push_base_pose`: returns (q_cmd, qd_cmd), each (1, J)."""
        c = self.cfg
        v_ff = 0.0
        if c['stabilize']:
            t, r = self._base_in_rest()
            r_t = r.transpose(1, 2)
            p = (r_t @ (self.pos_target_s - t)[..., None])[..., 0]
            self.pos_target = torch.maximum(torch.minimum(p, self._ws_hi), self._ws_lo)
            q, _, _ = self.kin.ik(self.q_goal, self.pos_target, r_t @ self.rot_target_s,
                                  iterations=c['stabilize_ik_iterations'], damping=c['ik_damping'],
                                  rot_weight=c['ik_rot_weight'], lower=self._lower, upper=self._upper)
            v_ff = (q - self.q_goal) / self._dt
            self.q_goal = q
            self._since_policy += self._dt
        dq = self.q_goal - self.q_cmd
        v_des = dq / self._step_dt
        v_stop = torch.sqrt(2.0 * self._a_max * dq.abs())
        v_lim = torch.minimum(self._v_max.expand_as(dq), v_stop)
        v_des = torch.maximum(torch.minimum(v_des, v_lim), -v_lim)
        if c['stabilize']:
            v_des = torch.maximum(torch.minimum(v_des + v_ff, self._v_max), -self._v_max)
        dv = v_des - self.qd_cmd
        dv = torch.maximum(torch.minimum(dv, self._a_max * self._dt), -self._a_max * self._dt)
        self.qd_cmd = self.qd_cmd + dv
        q_new = self.q_cmd + self.qd_cmd * self._dt
        q_cl = torch.maximum(torch.minimum(q_new, self._upper), self._lower)
        self.qd_cmd = torch.where(q_cl != q_new, torch.zeros_like(self.qd_cmd), self.qd_cmd)
        self.q_cmd = q_cl
        self.joint_lag = (self.q_goal - self.q_cmd).abs().max(dim=-1).values
        return self.q_cmd, self.qd_cmd


class GripperClose:
    """actions.GripperCloseAction: close (latched) when the action is below ``close_threshold``. The profiled motion
    itself is the Gazebo interface's (``/gripper/command``, profile velocity from the actual finger position, the same
    0.516 rad/s)."""

    def __init__(self, cfg):
        self.threshold = float(cfg.get('close_threshold', 0.0))
        self.latch = bool(cfg.get('latch_close', True))
        self.closed_pos = float(list(cfg['close_command_expr'].values())[0])
        self.open_pos = float(list(cfg['open_command_expr'].values())[0])
        self.reset()

    def reset(self):
        self.closing = False
        self.raw = 0.0

    def process(self, action):
        self.raw = float(action)
        close = self.raw < self.threshold
        self.closing = (self.closing or close) if self.latch else close
        return self.closed_pos if self.closing else self.open_pos
