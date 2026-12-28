"""Episode state of the drone_grasp_rl v2 task for one Gazebo arm: true geometry, grasp judge, terminations.

Sources (drone_grasp_rl, branch feat/grasp-task): ``tasks/grasp_v2/mdp/judge.py`` (``grasp_judge``: phases, grasp
confirmation from the gripper angle, hold and slip) and ``tasks/grasp_v2/mdp/terminations.py``. Line by line as there;
the Isaac scene reads become :class:`State` (the true state at one policy step, built by the node from the Gazebo
ground truth: boat pose and twist, joint states, drone pose and twist, contact forces).
"""
import math
from dataclasses import dataclass, field

import torch

from . import rot

APPROACH, CLOSING, HOLDING, SUCCESS, FAILED = 0, 1, 2, 3, 4
PHASE_NAMES = ('approach', 'closing', 'holding', 'success', 'failed')
FAIL_NONE, FAIL_MISSED, FAIL_TIMEOUT, FAIL_SLIP, FAIL_OPENED = 0, 1, 2, 3, 4
FAIL_NAMES = ('none', 'missed', 'timeout', 'slip', 'opened')


def F32(x):
    return torch.tensor(x, dtype=torch.float32)

TERMINATION_DEFAULTS = {
    'drone_collision': dict(threshold=0.5),
    'drone_pushed_closing': dict(max_offset=0.08, threshold=0.5, stage='any'),
    'propeller_strike': dict(),
    'left_after_near': dict(near=0.10, far=0.25),
    'workspace_exit': dict(margin=0.05),
    'drone_lost': dict(min_z=0.30, max_dist=1.6),
}


@dataclass
class State:
    """True state at one policy step, all in the world frame unless noted (torch, batch 1)."""
    base_pos: torch.Tensor            # arm base link (link0) origin (1, 3)
    base_quat: torch.Tensor           # (1, 4) xyzw
    base_lin_vel: torch.Tensor        # link0 origin velocity (1, 3)
    base_ang_vel: torch.Tensor        # (1, 3)
    q: torch.Tensor                   # arm joints (1, J) measured
    qd: torch.Tensor                  # (1, J)
    gripper_angle: float              # rh_r1_joint [rad]
    gripper_pos: torch.Tensor         # gripper body rh_p12_rn_base origin (1, 3)
    gripper_quat: torch.Tensor        # (1, 4)
    gripper_lin_vel: torch.Tensor     # gripper body origin velocity (1, 3)
    gripper_ang_vel: torch.Tensor     # (1, 3)
    camera_pos: torch.Tensor          # wrist_camera link origin (1, 3)
    camera_quat: torch.Tensor         # (1, 4)
    drone_pos: torch.Tensor           # drone body origin (1, 3)
    drone_quat: torch.Tensor          # (1, 4)
    drone_lin_vel: torch.Tensor       # (1, 3)
    drone_ang_vel: torch.Tensor       # (1, 3)
    drone_contact_N: float = 0.0      # largest contact force on the drone from the arm this step [N]
    drone_reference: torch.Tensor | None = None  # hover target of the drone (world) for drone_pushed
    time: float = 0.0                 # sim time [s]
    extra: dict = field(default_factory=dict)


class RobotBodies:
    """World poses and velocities of the gripper body and the wrist camera from the arm base state and the joints
    (FK and Jacobians of the drone_grasp_rl kinematics; ``kin_cls(urdf, base, tip, joint_names)``)."""

    def __init__(self, kin_cls, urdf, joint_names, base_link='link0', gripper_body='rh_p12_rn_base',
                 camera_body='wrist_camera'):
        self.grip = kin_cls(urdf, base_link, gripper_body, joint_names)
        self.cam = kin_cls(urdf, base_link, camera_body, joint_names)

    @staticmethod
    def _body(kin, q, qd, bpos, bquat, bvel, bw):
        p_b, r_b = kin.fk(q)
        jac = kin.jacobian(q)[0]
        v_b = (jac[:, :3] @ qd[..., None])[..., 0]
        w_b = (jac[:, 3:] @ qd[..., None])[..., 0]
        pos = bpos + rot.quat_apply(bquat, p_b)
        quat = rot.quat_mul(bquat, rot.quat_from_matrix(r_b).float())
        lin = bvel + torch.linalg.cross(bw, pos - bpos, dim=-1) + rot.quat_apply(bquat, v_b)
        ang = bw + rot.quat_apply(bquat, w_b)
        return pos, quat, lin, ang

    def __call__(self, q, qd, bpos, bquat, bvel, bw):
        return (self._body(self.grip, q, qd, bpos, bquat, bvel, bw),
                self._body(self.cam, q, qd, bpos, bquat, bvel, bw))


class Judge:
    """judge.grasp_judge for one env (call :meth:`step` once per policy step, after the physics steps)."""

    def __init__(self, params):
        p = dict(params)
        self.angle_range = tuple(p['angle_range'])
        self.empty_angle = float(p['empty_angle'])
        self.confirm_time = float(p['confirm_time'])
        self.stall_speed = float(p['stall_speed'])
        self.hold_time = float(p['hold_time'])
        self.slip_limit = float(p['slip_limit'])
        self.close_timeout = float(p['close_timeout'])
        self.tcp_off = torch.tensor([p['tcp_offset']], dtype=torch.float32)
        self.grasp_off = torch.tensor([p.get('grasp_offset', (0.0, 0.0, 0.0))], dtype=torch.float32)
        self.reset(0.0)

    # -- geometry (judge.tcp_pose_w, grasp_point_w, relative_velocity_w, grasp_in_tcp) --
    def tcp_pose_w(self, s: State):
        return s.gripper_pos + rot.quat_apply(s.gripper_quat, self.tcp_off), s.gripper_quat

    def grasp_point_w(self, s: State):
        return s.drone_pos + rot.quat_apply(s.drone_quat, self.grasp_off)

    def relative_velocity_w(self, s: State):
        v_tcp = s.gripper_lin_vel + torch.linalg.cross(s.gripper_ang_vel, rot.quat_apply(s.gripper_quat, self.tcp_off),
                                                       dim=-1)
        v_gp = s.drone_lin_vel + torch.linalg.cross(s.drone_ang_vel, rot.quat_apply(s.drone_quat, self.grasp_off),
                                                    dim=-1)
        return v_gp - v_tcp

    def grasp_in_tcp(self, s: State):
        tcp, q = self.tcp_pose_w(s)
        return rot.quat_apply_inverse(q, self.grasp_point_w(s) - tcp)

    def tilts(self, s: State):
        z = torch.tensor([[0.0, 0.0, 1.0]])
        a = rot.quat_apply(s.gripper_quat, z)
        d = rot.quat_apply(s.drone_quat, z)
        return torch.stack([torch.acos(a[:, 2].clamp(-1, 1)), torch.acos((a * d).sum(-1).clamp(-1, 1))], -1)

    @property
    def was_killed(self):
        return self.phase >= HOLDING

    def reset(self, gripper_angle):
        self.phase, self.fail_reason = APPROACH, FAIL_NONE
        # times as float32, as Isaac's tensors: 15 x (1/30 s) adds up to >= 0.5 s there (not in float64), so the
        # confirmation comes at the same step
        self.t_close, self.in_range_time, self.t_confirm = F32(0.0), F32(0.0), F32(0.0)
        self.grasp_rel0 = torch.zeros(1, 3)
        self.slip = self.close_error = self.dist_close = self.contact_speed = 0.0
        self.tilt_close = torch.zeros(1, 2)
        self.dist = 0.0
        self._contact_set = self.gripped = self.closing_ended = self.success_now = self.failed_now = False
        self.time = F32(0.0)
        self.prev_angle = float(gripper_angle)
        self.confirm_angle = 0.0

    def step(self, s: State, closing, dt):
        self.time = self.time + F32(dt)
        angle = float(s.gripper_angle)
        speed = float(abs(F32(angle) - F32(self.prev_angle)) / F32(dt))
        self.prev_angle = angle
        rel = self.grasp_in_tcp(s)
        self.dist = float(rel.norm())
        rel_vel = self.relative_velocity_w(s)

        if self.phase == APPROACH and closing:
            self.phase = CLOSING
            self.t_close = self.time
            self.tilt_close = self.tilts(s)
            self.dist_close = self.dist
            self.in_range_time = 0.0

        in_range = self.angle_range[0] <= angle <= self.angle_range[1]
        is_closing = self.phase == CLOSING
        stopped_in_range = in_range and speed < self.stall_speed
        self.in_range_time = self.in_range_time + F32(dt) if (is_closing and stopped_in_range) else F32(0.0)
        self.gripped |= is_closing and stopped_in_range
        confirmed = is_closing and bool(self.in_range_time >= self.confirm_time)
        missed = is_closing and angle >= self.empty_angle
        timeout = is_closing and not confirmed and not missed and bool(self.time - self.t_close > self.close_timeout)
        failed_close = (missed or timeout) and not confirmed
        self.closing_ended = confirmed or failed_close
        touch = is_closing and not self._contact_set and ((speed < self.stall_speed and angle > 0.05)
                                                          or self.closing_ended)
        if touch:
            self.contact_speed = float(rel_vel.norm())
        self._contact_set |= touch
        if self.closing_ended:
            self.close_error = float(rel.norm())

        if confirmed:
            self.phase = HOLDING
            self.t_confirm = self.time
            self.grasp_rel0 = rel
            self.confirm_angle = angle
        if missed:
            self.fail_reason = FAIL_MISSED
        if timeout:
            self.fail_reason = FAIL_TIMEOUT

        holding = self.phase == HOLDING and not confirmed
        if self.phase == HOLDING:
            self.slip = float((rel - self.grasp_rel0).norm())
        slipped = holding and self.slip > self.slip_limit
        opened = holding and not slipped and not in_range
        if slipped:
            self.fail_reason = FAIL_SLIP
        if opened:
            self.fail_reason = FAIL_OPENED
        held = holding and not slipped and not opened and bool(self.time - self.t_confirm >= self.hold_time)
        self.failed_now = failed_close or slipped or opened
        self.success_now = held
        if self.failed_now:
            self.phase = FAILED
        if held:
            self.phase = SUCCESS
        return held

    def summary(self):
        return dict(phase=PHASE_NAMES[self.phase], fail_reason=FAIL_NAMES[self.fail_reason],
                    t_close=round(float(self.t_close), 3), t_confirm=round(float(self.t_confirm), 3),
                    dist_close=round(self.dist_close, 4), close_error=round(self.close_error, 4),
                    contact_speed=round(self.contact_speed, 4), slip=round(self.slip, 4),
                    confirm_angle=round(self.confirm_angle, 4),
                    tilt_close_deg=[round(math.degrees(float(x)), 2) for x in self.tilt_close[0]])


class Terminations:
    """The run's termination terms after the judge (terminations.py), in the env.yaml order; ``time_out`` is the
    caller's (episode length)."""

    def __init__(self, checkpoint, ws_lo, ws_hi):
        self.terms = {}
        for name, d in TERMINATION_DEFAULTS.items():
            p = checkpoint.termination_params(name)
            if p is None:
                continue
            q = dict(d)
            q.update({k: v for k, v in p.items() if not isinstance(v, dict)})
            self.terms[name] = q
        ps = self.terms.get('propeller_strike')
        if ps is not None:
            self.pts = torch.tensor(ps['points_tcp'], dtype=torch.float32)
            self.hubs = torch.tensor(ps['hubs'], dtype=torch.float32)
        self.ws_lo, self.ws_hi = ws_lo, ws_hi
        self.reset()

    def reset(self):
        self.was_near = False

    def step(self, s: State, judge: Judge, tcp_b):
        """Names of the terms that end the episode at this step (empty: none)."""
        out = []
        t = self.terms
        if 'drone_collision' in t and judge.phase == APPROACH and s.drone_contact_N > t['drone_collision']['threshold']:
            out.append('drone_collision')
        if 'drone_pushed_closing' in t and s.drone_reference is not None:
            p = t['drone_pushed_closing']
            off = float((s.drone_pos - s.drone_reference).norm())
            pushed = judge.phase == CLOSING and off > p['max_offset'] and s.drone_contact_N > p['threshold']
            stage = p['stage']
            if pushed and (stage == 'any' or (stage == 'closing') != judge.gripped):
                out.append('drone_pushed_closing')
        if 'propeller_strike' in t and judge.phase < HOLDING:
            tcp_w, q_w = judge.tcp_pose_w(s)
            k = self.pts.shape[0]
            p_w = tcp_w[:, None] + rot.quat_apply(q_w[:, None].expand(-1, k, -1), self.pts[None])
            if t['propeller_strike'].get('camera_body'):
                p_w = torch.cat([p_w, s.camera_pos[:, None]], dim=1)
            h = self.hubs.shape[0]
            hubs_w = s.drone_pos[:, None] + rot.quat_apply(s.drone_quat[:, None].expand(-1, h, -1), self.hubs[None])
            if float((p_w[:, :, None] - hubs_w[:, None]).norm(dim=-1).min()) < t['propeller_strike']['radius']:
                out.append('propeller_strike')
        if 'left_after_near' in t:
            p = t['left_after_near']
            self.was_near |= judge.dist < p['near']
            if self.was_near and judge.dist > p['far'] and judge.phase == APPROACH:
                out.append('left_after_near')
        if 'workspace_exit' in t:
            m = t['workspace_exit']['margin']
            if bool(((tcp_b < self.ws_lo - m) | (tcp_b > self.ws_hi + m)).any()):
                out.append('workspace_exit')
        if 'drone_lost' in t:
            p = t['drone_lost']
            d_b = rot.quat_apply_inverse(s.base_quat, s.drone_pos - s.base_pos)
            if float(d_b[0, 2]) < p['min_z'] or float(d_b.norm()) > p['max_dist']:
                out.append('drone_lost')
        return out


def drone_truth(s: State, judge: Judge, marker_seen):
    """drone_estimate._truth: (1, 17) e^B, rate, yaw (sin, cos), camera-to-drone line, TCP quaternion (all base
    frame), seen, seen (realistic = seen here)."""
    bq = s.base_quat
    tcp_w, tcp_q = judge.tcp_pose_w(s)
    e_b = rot.quat_apply_inverse(bq, judge.grasp_point_w(s) - tcp_w)
    w_b = rot.quat_apply_inverse(bq, s.base_ang_vel)
    rate = rot.quat_apply_inverse(bq, judge.relative_velocity_w(s)) - torch.linalg.cross(w_b, e_b, dim=-1)
    qd = rot.quat_mul(rot.quat_conjugate(bq), s.drone_quat)
    yaw = rot.euler_xyz_from_quat(qd)[2]
    los = rot.quat_apply_inverse(bq, s.drone_pos - s.camera_pos)
    tcp_qb = rot.quat_mul(rot.quat_conjugate(bq), tcp_q)
    seen = torch.tensor([[float(marker_seen)]])
    return torch.cat([e_b, rate, torch.sin(yaw)[:, None], torch.cos(yaw)[:, None], los, tcp_qb, seen, seen], dim=-1)
