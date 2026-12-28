"""Synthetic episode for the offline parity check (scripts/check_rl_offline.py): the same inputs drive this package's
port and the drone_grasp_rl classes themselves (scripts/isaac_reference.py, run with drone_grasp_rl's Python).

torch only (no ROS, no Isaac Lab), so both Python environments import it. A rigid base moves on sums of sines around a
rest pose (heave, surge, sway, roll, pitch, yaw), the arm joints follow the commands one physics step late, the
gripper closes at the profile speed and stops on the drone when the grasp point is within 2 cm of the TCP, the drone
hovers on small sines. The two sides run the same loop (:func:`run`) through an adapter with the Isaac env step order.
"""
import math

import torch

from . import rot

REST_POS = (1.0, 2.0, 0.5)
REST_YAW = 0.3
# (amplitude, period [s], phase) per base axis: x, y, z [m], roll, pitch, yaw [rad], in the rest frame
BASE_SINES = {
    'calm': [[], [], [], [], [], []],
    'waves': [[(0.03, 6.0, 0.2)], [(0.025, 7.0, 1.0)], [(0.05, 5.0, 0.0), (0.01, 2.3, 0.5)],
              [(math.radians(3.0), 4.5, 0.3)], [(math.radians(2.0), 5.5, 1.2)], [(math.radians(2.0), 9.0, 2.0)]],
}
DRONE_REST = (0.62, 0.04, 0.86)      # drone body origin in the rest frame [m]
DRONE_YAW = 0.5                      # [rad] relative to the rest yaw
DRONE_SINES = [[(0.01, 3.0, 0.0)], [(0.008, 4.0, 1.0)], [(0.006, 2.5, 0.5)]]
GRIP_STALL = 0.6                     # [rad] the fingers stop here on the drone
GRIP_CAPTURE = 0.02                  # [m] grasp point within this of the TCP when the closing reaches GRIP_STALL


def _sines(spec, t):
    v = sum((a * math.sin(2 * math.pi * t / T + ph) for a, T, ph in spec), 0.0)
    d = sum((a * 2 * math.pi / T * math.cos(2 * math.pi * t / T + ph) for a, T, ph in spec), 0.0)
    return v, d


def base_motion(t, kind):
    """Base pose in the rest frame at time t: position (3,), rpy (3,) and their rates."""
    vals = [_sines(s, t) for s in BASE_SINES[kind]]
    return [v for v, _ in vals], [d for _, d in vals]


def _quat_rpy(r, p, y):
    return rot.quat_from_euler_xyz(torch.tensor(r), torch.tensor(p), torch.tensor(y)).float()


def rest_quat():
    return _quat_rpy(0.0, 0.0, REST_YAW)


def base_pose(t, kind):
    """World pose and velocity of the arm base: pos (1, 3), quat (1, 4), lin vel (1, 3), ang vel (1, 3); and the pose
    in the rest frame ((1, 3), (1, 4))."""
    (x, y, z, r, p, w), (dx, dy, dz, dr, dp, dw) = base_motion(t, kind)
    q_rel = _quat_rpy(r, p, w)[None]
    t_rel = torch.tensor([[x, y, z]])
    qr = rest_quat()[None]
    pos = torch.tensor([REST_POS]) + rot.quat_apply(qr, t_rel)
    quat = rot.quat_mul(qr, q_rel)
    vel = rot.quat_apply(qr, torch.tensor([[dx, dy, dz]]))
    # Euler rates -> angular velocity (Z-Y-X: w = Rz Ry (dr x) + Rz (dp y) + dw z), in the rest frame
    cy, sy, cp, sp = math.cos(w), math.sin(w), math.cos(p), math.sin(p)
    w_rel = torch.tensor([[cy * cp * dr - sy * dp, sy * cp * dr + cy * dp, -sp * dr + dw]])
    return pos, quat, vel, rot.quat_apply(qr, w_rel), (t_rel, q_rel)


def drone_pose(t):
    vals = [_sines(s, t) for s in DRONE_SINES]
    qr = rest_quat()[None]
    p_rel = torch.tensor([[DRONE_REST[i] + vals[i][0] for i in range(3)]])
    pos = torch.tensor([REST_POS]) + rot.quat_apply(qr, p_rel)
    quat = rot.quat_mul(qr, _quat_rpy(0.0, 0.0, DRONE_YAW)[None])
    vel = rot.quat_apply(qr, torch.tensor([[vals[i][1] for i in range(3)]]))
    return pos, quat, vel, torch.zeros(1, 3)


class Bodies:
    """World poses and velocities of the robot bodies from the base state and the joints (FK and Jacobians of the
    drone_grasp_rl kinematics class given)."""

    def __init__(self, kin_cls, urdf, joint_names):
        self.grip = kin_cls(urdf, 'link0', 'rh_p12_rn_base', joint_names)
        self.cam = kin_cls(urdf, 'link0', 'wrist_camera', joint_names)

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


class GripperSim:
    """Gripper angle: toward the target at 0.516 rad/s; stops at GRIP_STALL when the drone is in the fingers."""

    def __init__(self):
        self.angle, self.stalled = 0.0, False

    def step(self, target, dt, captured):
        if self.stalled:
            return self.angle
        step = 0.516 * dt
        new = self.angle + max(-step, min(step, target - self.angle))
        if captured and self.angle < GRIP_STALL <= new:
            new, self.stalled = GRIP_STALL, True
        self.angle = new
        return new


def state_dict(t, kind, q, qd, grip_angle, bodies):
    bpos, bquat, bvel, bw, rest = base_pose(t, kind)
    (gp, gq, gv, gw), (cp, cq, _, _) = bodies(q, qd, bpos, bquat, bvel, bw)
    dpos, dquat, dvel, dw = drone_pose(t)
    return dict(time=t, base_pos=bpos, base_quat=bquat, base_lin_vel=bvel, base_ang_vel=bw, q=q.clone(),
                qd=qd.clone(), gripper_angle=grip_angle, gripper_pos=gp, gripper_quat=gq, gripper_lin_vel=gv,
                gripper_ang_vel=gw, camera_pos=cp, camera_quat=cq, drone_pos=dpos, drone_quat=dquat,
                drone_lin_vel=dvel, drone_ang_vel=dw, rest=rest)


def hp_past(kind, t0, length, dt, delay=0.0):
    """Heave and yaw of the base in the rest frame at t0 - delay - dt * (length - 1 ... 0): (2, length)."""
    out = torch.zeros(2, length)
    for i in range(length):
        (_, _, z, _, _, yaw), _ = base_motion(t0 - delay - dt * (length - 1 - i), kind)
        out[0, i], out[1, i] = z, yaw
    return out


def scripted_action(s):
    """Actions that steer the TCP onto the true grasp point and close there (the "scripted" episodes: same actions on
    both sides, so the actor's sensitivity does not amplify float rounding)."""
    tcp = s['gripper_pos'] + rot.quat_apply(s['gripper_quat'], torch.tensor([[0.0, 0.0, 0.11]]))
    gpt = s['drone_pos'] + rot.quat_apply(s['drone_quat'], torch.tensor([[-0.004, 0.0, -0.0083]]))
    e_b = rot.quat_apply_inverse(s['base_quat'], gpt - tcp)
    a = (0.6 * e_b / 0.015).clamp(-1.0, 1.0)
    g = -2.0 if float(e_b.norm()) < 0.006 else 2.0
    return torch.cat([a, torch.tensor([[g]])], dim=-1)


def run(adapter, kind, steps, q0, kin_cls, urdf, joint_names, physics_dt, decimation, t0=20.0, policy='actor'):
    """The Isaac env loop on the synthetic world with one adapter (methods reset, observe, act, physics, judge).
    ``policy``: "actor" (the checkpoint's actor) or "scripted" (:func:`scripted_action`). Returns a dict of per-step
    tensors: obs (steps+1, N), action (steps, 4), q_cmd (steps*decimation, J), phase, done reasons."""
    bodies = Bodies(kin_cls, urdf, joint_names)
    grip = GripperSim()
    q, qd = torch.tensor([q0], dtype=torch.float32), torch.zeros(1, len(q0))
    t = t0
    s = state_dict(t, kind, q, qd, grip.angle, bodies)
    adapter.reset(s)
    rec = {'obs': [adapter.observe(s)], 'action': [], 'q_cmd': [], 'qd_cmd': [], 'phase': [], 'reasons': []}
    grip_target = 0.0
    for _ in range(steps):
        a, grip_target = adapter.act(s, scripted_action(s) if policy == 'scripted' else None)
        rec['action'].append(a.reshape(1, -1))
        for _ in range(decimation):
            bpos, bquat, _, _, rest = base_pose(t, kind)
            q_cmd, qd_cmd = adapter.physics(s, rest)
            rec['q_cmd'].append(q_cmd.reshape(1, -1).clone())
            rec['qd_cmd'].append(qd_cmd.reshape(1, -1).clone())
            q, qd = q_cmd.reshape(1, -1).clone(), qd_cmd.reshape(1, -1).clone()
            t += physics_dt
            tcp = s['gripper_pos'] + rot.quat_apply(s['gripper_quat'], torch.tensor([[0.0, 0.0, 0.11]]))
            gpt = s['drone_pos'] + rot.quat_apply(s['drone_quat'], torch.tensor([[-0.004, 0.0, -0.0083]]))
            grip.step(grip_target, physics_dt, float((gpt - tcp).norm()) < GRIP_CAPTURE)
            s = state_dict(t, kind, q, qd, grip.angle, bodies)
        phase, reasons = adapter.judge(s)
        rec['phase'].append(phase)
        rec['reasons'].append(reasons)
        rec['obs'].append(adapter.observe(s))
        if reasons:
            break
    out = {k: torch.cat(v) for k, v in rec.items() if k in ('obs', 'action', 'q_cmd', 'qd_cmd')}
    out['phase'] = torch.tensor(rec['phase'])
    out['reasons'] = rec['reasons']
    return out
