"""Quaternion helpers with the Isaac Lab 3.0 conventions the drone_grasp_rl v2 code uses (``isaaclab.utils.math``).

Quaternions are (x, y, z, w), batched (..., 4), torch. Euler angles are the Isaac Lab "XYZ" ones:
``quat_from_euler_xyz(r, p, y) = Rz(y) Ry(p) Rx(r)``.
"""
import math

import torch


def normalize(q):
    return torch.nn.functional.normalize(q, dim=-1)


def quat_conjugate(q):
    return torch.cat([-q[..., :3], q[..., 3:]], dim=-1)


def quat_mul(q1, q2):
    x1, y1, z1, w1 = q1.unbind(-1)
    x2, y2, z2, w2 = q2.unbind(-1)
    return torch.stack([w1 * x2 + x1 * w2 + y1 * z2 - z1 * y2,
                        w1 * y2 - x1 * z2 + y1 * w2 + z1 * x2,
                        w1 * z2 + x1 * y2 - y1 * x2 + z1 * w2,
                        w1 * w2 - x1 * x2 - y1 * y2 - z1 * z2], dim=-1)


def quat_apply(q, v):
    xyz, w = q[..., :3], q[..., 3:]
    t = 2.0 * torch.linalg.cross(xyz, v, dim=-1)
    return v + w * t + torch.linalg.cross(xyz, t, dim=-1)


def quat_apply_inverse(q, v):
    return quat_apply(quat_conjugate(q), v)


def matrix_from_quat(q):
    x, y, z, w = q.unbind(-1)
    two_s = 2.0 / (q * q).sum(-1)
    o = torch.stack([1 - two_s * (y * y + z * z), two_s * (x * y - z * w), two_s * (x * z + y * w),
                     two_s * (x * y + z * w), 1 - two_s * (x * x + z * z), two_s * (y * z - x * w),
                     two_s * (x * z - y * w), two_s * (y * z + x * w), 1 - two_s * (x * x + y * y)], -1)
    return o.reshape(q.shape[:-1] + (3, 3))


def quat_from_matrix(m):
    """Rotation matrices (..., 3, 3) -> quaternions (x, y, z, w) with w >= 0 (Shepperd)."""
    m = m.to(torch.float64)
    tr = m[..., 0, 0] + m[..., 1, 1] + m[..., 2, 2]
    cands = torch.stack([
        torch.stack([m[..., 2, 1] - m[..., 1, 2], m[..., 0, 2] - m[..., 2, 0], m[..., 1, 0] - m[..., 0, 1], 1 + tr], -1),
        torch.stack([1 + m[..., 0, 0] - m[..., 1, 1] - m[..., 2, 2], m[..., 0, 1] + m[..., 1, 0],
                     m[..., 0, 2] + m[..., 2, 0], m[..., 2, 1] - m[..., 1, 2]], -1),
        torch.stack([m[..., 0, 1] + m[..., 1, 0], 1 - m[..., 0, 0] + m[..., 1, 1] - m[..., 2, 2],
                     m[..., 1, 2] + m[..., 2, 1], m[..., 0, 2] - m[..., 2, 0]], -1),
        torch.stack([m[..., 0, 2] + m[..., 2, 0], m[..., 1, 2] + m[..., 2, 1],
                     1 - m[..., 0, 0] - m[..., 1, 1] + m[..., 2, 2], m[..., 1, 0] - m[..., 0, 1]], -1)], -2)
    diag = torch.stack([tr, m[..., 0, 0], m[..., 1, 1], m[..., 2, 2]], -1)
    k = diag.argmax(-1)
    q = torch.gather(cands, -2, k[..., None, None].expand(*k.shape, 1, 4)).squeeze(-2)
    q = normalize(q)
    return torch.where(q[..., 3:] < 0, -q, q)


def quat_from_euler_xyz(roll, pitch, yaw):
    cy, sy = torch.cos(yaw * 0.5), torch.sin(yaw * 0.5)
    cr, sr = torch.cos(roll * 0.5), torch.sin(roll * 0.5)
    cp, sp = torch.cos(pitch * 0.5), torch.sin(pitch * 0.5)
    return torch.stack([cy * sr * cp - sy * cr * sp, cy * cr * sp + sy * sr * cp,
                        sy * cr * cp - cy * sr * sp, cy * cr * cp + sy * sr * sp], dim=-1)


def euler_xyz_from_quat(q):
    x, y, z, w = q.unbind(-1)
    roll = torch.atan2(2.0 * (w * x + y * z), 1 - 2.0 * (x * x + y * y))
    sinp = 2.0 * (w * y - z * x)
    pitch = torch.where(sinp.abs() >= 1, torch.sign(sinp) * (math.pi / 2.0), torch.asin(sinp.clamp(-1.0, 1.0)))
    yaw = torch.atan2(2.0 * (w * z + x * y), 1 - 2.0 * (y * y + z * z))
    return roll, pitch, yaw


def yaw_of(q):
    x, y, z, w = q.unbind(-1)
    return torch.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))


def yaw_quat(q):
    yaw = yaw_of(q)
    zero = torch.zeros_like(yaw)
    return torch.stack([zero, zero, torch.sin(yaw / 2), torch.cos(yaw / 2)], dim=-1)


def quat_from_angle_axis(angle, axis):
    theta = (angle / 2).unsqueeze(-1)
    return normalize(torch.cat([axis * torch.sin(theta), torch.cos(theta)], dim=-1))


def small_rotation(angles):
    """Quaternion of a small rotation vector (..., 3) [rad] (drone_grasp_rl sensors._small_rotation)."""
    return quat_from_angle_axis(angles.norm(dim=-1), torch.nn.functional.normalize(angles, dim=-1))


def wrap_to_pi(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


def rpy_to_matrix(rpy):
    """(..., 3) roll, pitch, yaw -> Rz Ry Rx (drone_grasp_rl assets/base_imu.rpy_to_matrix)."""
    return matrix_from_quat(quat_from_euler_xyz(rpy[..., 0], rpy[..., 1], rpy[..., 2]))


def matrix_to_rpy(m):
    """(..., 3, 3) -> roll, pitch, yaw of Rz Ry Rx (drone_grasp_rl assets/base_imu.matrix_to_rpy)."""
    return torch.stack([torch.atan2(m[..., 2, 1], m[..., 2, 2]), torch.asin((-m[..., 2, 0]).clamp(-1.0, 1.0)),
                        torch.atan2(m[..., 1, 0], m[..., 0, 0])], -1)


def quat_to_rpy(q):
    """(..., 4) -> roll, pitch, yaw (drone_grasp_rl assets/base_imu.quat_to_rpy)."""
    return matrix_to_rpy(matrix_from_quat(q))
