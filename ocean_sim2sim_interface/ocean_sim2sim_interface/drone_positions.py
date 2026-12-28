"""Drone start positions for evaluation: position groups, sampling and the per-position labels.

A position is the drone GRASP POINT in the level robot base frame at the reset (x forward, y left, z up; yaw = the base
heading), as drone_grasp_rl v2 places the drone (``reset_drone_in_region``: grasp point uniform in a box given in the
arm base frame). The drone body origin is the grasp point minus the drone's grasp offset (body frame) turned by the
drone yaw. The positions file (YAML, e.g. config/rb10_drone_positions.yaml) has

    train_box:  [[x, y, z], [x, y, z]]     training reset box of the grasp point (labels: distance from it)
    filter_box: [[x, y, z], [x, y, z]]     TCP target box of the policy's safety filter (labels: inside or not)
    view: {...}                            marker-in-view test at the start pose (see marker_view)
    groups:
      <name>:
        desc: text
        motions: [static, hover, rc, follow_hold, follow_sweep_y, follow_sweep_x]   drone motions allowed here
        box: [[x, y, z], [x, y, z]]        grasp point uniform in the box, or
        points: {<point name>: {pos: [x, y, z], reach: true|false|null}}   named points (reach: the
                                           arm reach map label, written by check_drone_positions --reach-map)
        jitter: 0.0                        [m] uniform +- per axis around a named point (optional)

Pure numpy / PyYAML (the scene node and the offline check use it). Random draws come from string seeds
(``random.Random('yaw/<seed>/<k>')``): the same seed and reset count give the same draw in any Python run.
"""
import math
import os
import random
import xml.etree.ElementTree as ET

import numpy as np
import yaml

MOTIONS = ('static', 'hover', 'rc', 'follow_hold', 'follow_sweep_y', 'follow_sweep_x')


def resolve_positions_file(name):
    """A positions file name: absolute path as is, else in this package's installed config folder."""
    if os.path.isabs(name):
        return name
    from ament_index_python.packages import get_package_share_directory
    return os.path.join(get_package_share_directory('ocean_sim2sim_interface'), 'config', name)


def motion_label(drone_mode, drone_motion, follow_mode):
    """Drone motion of the scene as one of MOTIONS (drone_mode fixed: the anchor holds it = static)."""
    if drone_mode != 'px4':
        return 'static'
    if drone_motion == 'follow':
        return 'follow_' + ('sweep_y' if follow_mode == 'sweep' else follow_mode)
    return drone_motion


def rot_z(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])


def rpy_matrix(r, p, y):
    cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(y), math.sin(y)
    return np.array([[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                     [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
                     [-sp, cp * sr, cp * cr]])


def box_distance(p, box):
    """Distance [m] of p from the box (0 inside)."""
    lo, hi = np.asarray(box[0], float), np.asarray(box[1], float)
    p = np.asarray(p, float)
    return float(np.linalg.norm(np.maximum(0.0, np.maximum(lo - p, p - hi))))


def in_box(p, box, tol=1e-9):
    lo, hi = np.asarray(box[0], float), np.asarray(box[1], float)
    p = np.asarray(p, float)
    return bool(np.all(p >= lo - tol) and np.all(p <= hi + tol))


def body_from_grasp(grasp, yaw, grasp_offset):
    """Drone body origin (level base frame) for the grasp point at drone yaw (relative to the base heading)."""
    return np.asarray(grasp, float) - rot_z(yaw) @ np.asarray(grasp_offset, float)


def marker_from_sdf(sdf_text, frame='aruco_0_frame'):
    """(position (3,), rotation (3, 3)) of the marker frame in the drone body frame from the model SDF, None if the
    model has no such frame (plain drone). The frame is the OpenCV marker frame: z = the sticker normal (outwards)."""
    root = ET.fromstring(sdf_text)
    for f in root.iter('frame'):
        if f.get('name') != frame:
            continue
        pose = f.find('pose')
        if pose is not None and pose.get('relative_to', f.get('attached_to', 'body')) != 'body':
            raise ValueError(f'{frame}: pose relative to {pose.get("relative_to")}, expected body')
        v = [float(x) for x in (pose.text.split() if pose is not None else [0] * 6)]
        return np.array(v[:3]), rpy_matrix(*v[3:6])
    return None


def _project(view, Rc, tc, p):
    q = Rc.T @ (np.asarray(p, float) - tc)
    if q[2] <= 1e-6:
        return None
    return view['fx'] * q[0] / q[2] + view['cx'], view['fy'] * q[1] / q[2] + view['cy']


def marker_view(T_cam, body, yaw, marker, view, mask=None):
    """Isaac v2 marker view test (drone_grasp_rl tasks/grasp_v2/mdp/sensors.py drone_estimate): the whole black square
    inside the color image with margin_px to spare, its centre depth along the optical axis within depth, and the
    sticker facing the camera within max_angle_deg; with mask (occluder_mask: the gripper in the image) also the
    Isaac realistic finger test: none of a 3 x 3 grid over the black square times occlusion_grid_scale (plus half the
    quiet zone) behind the gripper; with view min_marker_px the shortest projected edge at least that (detection
    limit of the Gazebo image, not part of the Isaac test). T_cam: camera optical frame (x right, y down, z forward) in the level base frame
    (4x4). body: drone body origin, yaw: drone yaw, marker: marker_from_sdf. Returns a dict (visible, occluded,
    depth, angle_deg, inside_image, marker_px = shortest projected edge [px], pixel corner box)."""
    m_pos, m_rot = marker
    R = rot_z(yaw)
    c = np.asarray(body, float) + R @ m_pos
    Rm = R @ m_rot
    h = float(view['marker_size']) / 2.0
    Rc, tc = T_cam[:3, :3], T_cam[:3, 3]
    W, H, mg = float(view['width']), float(view['height']), float(view['margin_px'])
    uv = [_project(view, Rc, tc, c + Rm @ np.array([sx * h, sy * h, 0.0]))
          for sx, sy in ((-1, -1), (1, -1), (1, 1), (-1, 1))]
    inside = all(a is not None and mg <= a[0] <= W - 1 - mg and mg <= a[1] <= H - 1 - mg for a in uv)
    edge = None
    if all(a is not None for a in uv):
        edge = min(math.dist(uv[i], uv[(i + 1) % 4]) for i in range(4))
    occluded = False
    if mask is not None:
        g = h * float(view.get('occlusion_grid_scale', 7.0 / 6.0))
        for gx in (-1, 0, 1):
            for gy in (-1, 0, 1):
                a = _project(view, Rc, tc, c + Rm @ np.array([gx * g, gy * g, 0.0]))
                if a is None:
                    continue
                ui, vi = int(round(a[0])), int(round(a[1]))
                if 0 <= vi < mask.shape[0] and 0 <= ui < mask.shape[1] and mask[vi, ui]:
                    occluded = True
    depth = float((Rc.T @ (c - tc))[2])
    to_cam = tc - c
    cos = float(Rm[:, 2] @ to_cam / max(np.linalg.norm(to_cam), 1e-9))
    angle = math.degrees(math.acos(max(-1.0, min(1.0, cos))))
    d0, d1 = view['depth']
    big = edge is not None and edge >= float(view.get('min_marker_px', 0.0))
    visible = bool(inside and not occluded and big and d0 <= depth <= d1 and angle <= float(view['max_angle_deg']))
    us = [a[0] for a in uv if a is not None]
    vs = [a[1] for a in uv if a is not None]
    return {'visible': visible, 'occluded': occluded, 'depth': round(depth, 4), 'angle_deg': round(angle, 2),
            'inside_image': bool(inside), 'marker_px': None if edge is None else round(edge, 1),
            'pixel_box': [round(min(us), 1), round(min(vs), 1), round(max(us), 1), round(max(vs), 1)] if us else None}


# ---------------------------------------------------------------- the gripper in the wrist image
def load_stl(path):
    """Triangles (N, 3, 3) of a binary or ASCII STL."""
    import struct
    with open(path, 'rb') as f:
        data = f.read()
    n = struct.unpack('<I', data[80:84])[0] if len(data) >= 84 else 0
    if len(data) == 84 + 50 * n:
        a = np.frombuffer(data, dtype=np.dtype([('n', '<f4', 3), ('v', '<f4', (3, 3)), ('a', '<u2')]), count=n, offset=84)
        return a['v'].astype(float)
    vs = [[float(x) for x in ln.split()[1:4]] for ln in data.decode('ascii', 'ignore').splitlines()
          if ln.strip().startswith('vertex')]
    return np.array(vs, float).reshape(-1, 3, 3)


def resolve_package_uri(uri):
    if uri.startswith('package://'):
        from ament_index_python.packages import get_package_share_directory
        pkg, rel = uri[len('package://'):].split('/', 1)
        return os.path.join(get_package_share_directory(pkg), rel)
    if uri.startswith('file://'):
        return uri[len('file://'):]
    return uri


def occluder_mask(urdf, base_link, camera_link, q, view, near=0.005):
    """Image mask (H, W) bool of what the robot puts in front of the wrist camera at joint values q (dict, mimic
    joints follow their joint): the visuals of every link that moves with the camera (the subtree of the link above
    the camera's first moving joint, e.g. link6: wrist mount, gripper, fingers) except the camera housing (the parent
    link of camera_link and its subtree). STL meshes and boxes / cylinders / spheres; other meshes are skipped (listed
    in the second return value). Same pinhole as marker_view, nothing closer than near [m]."""
    import cv2
    from ocean_sim2sim_interface.kinematics import Chain
    root = ET.fromstring(urdf)
    joints = {j.find('child').get('link'): j for j in root.findall('joint')}
    kids = {}
    for c, j in joints.items():
        kids.setdefault(j.find('parent').get('link'), []).append(c)
    qq = dict(q)
    for j in root.findall('joint'):
        m = j.find('mimic')
        if m is not None and j.get('name') not in qq:
            qq[j.get('name')] = (float(m.get('multiplier', 1.0)) * qq.get(m.get('joint'), 0.0)
                                 + float(m.get('offset', 0.0)))
    carrier = camera_link
    while carrier in joints and joints[carrier].get('type') == 'fixed':
        carrier = joints[carrier].find('parent').get('link')
    housing = joints[camera_link].find('parent').get('link')

    def subtree(link):
        out, todo = [], [link]
        while todo:
            x = todo.pop()
            out.append(x)
            todo += kids.get(x, [])
        return out
    links = [x for x in subtree(carrier) if x not in set(subtree(housing))]
    cam = Chain(urdf, base_link, camera_link)
    T_cam_inv = np.linalg.inv(cam.fk([qq.get(j, 0.0) for j in cam.joints]))
    H, W = int(view['height']), int(view['width'])
    mask = np.zeros((H, W), np.uint8)
    skipped = []
    by_name = {x.get('name'): x for x in root.findall('link')}
    for name in links:
        link = by_name.get(name)
        if link is None:
            continue
        ch = Chain(urdf, base_link, name)
        T = T_cam_inv @ ch.fk([qq.get(j, 0.0) for j in ch.joints])
        for vis in link.findall('visual'):
            o = vis.find('origin')
            To = np.eye(4)
            if o is not None:
                To[:3, :3] = rpy_matrix(*[float(v) for v in o.get('rpy', '0 0 0').split()])
                To[:3, 3] = [float(v) for v in o.get('xyz', '0 0 0').split()]
            M = T @ To
            g = vis.find('geometry')[0]
            if g.tag == 'mesh':
                if not g.get('filename', '').lower().endswith('.stl'):
                    skipped.append(f'{name}: {g.get("filename")}')
                    continue
                scale = np.array([float(v) for v in (g.get('scale') or '1 1 1').split()])
                tri = load_stl(resolve_package_uri(g.get('filename'))) * scale
                P = tri.reshape(-1, 3) @ M[:3, :3].T + M[:3, 3]
                ok = (P[:, 2] > near).reshape(-1, 3).all(axis=1)
                P = P.reshape(-1, 3, 3)[ok]
                if len(P):
                    uv = np.stack([view['fx'] * P[..., 0] / P[..., 2] + view['cx'],
                                   view['fy'] * P[..., 1] / P[..., 2] + view['cy']], axis=-1)
                    uv = np.clip(np.round(uv * 4), -4e6, 4e6).astype(np.int32)
                    cv2.fillPoly(mask, list(uv), 255, lineType=cv2.LINE_8, shift=2)
                continue
            if g.tag == 'box':
                sx, sy, sz = (float(v) / 2 for v in g.get('size').split())
                pts = np.array([[a, b, c] for a in (-sx, sx) for b in (-sy, sy) for c in (-sz, sz)])
            elif g.tag == 'cylinder':
                r, ln = float(g.get('radius')), float(g.get('length')) / 2
                t = np.linspace(0, 2 * math.pi, 48, endpoint=False)
                pts = np.array([[r * math.cos(a), r * math.sin(a), z] for z in (-ln, ln) for a in t])
            elif g.tag == 'sphere':
                r = float(g.get('radius'))
                v = np.random.default_rng(0).normal(size=(400, 3))
                pts = r * v / np.linalg.norm(v, axis=1, keepdims=True)
            else:
                skipped.append(f'{name}: {g.tag}')
                continue
            P = pts @ M[:3, :3].T + M[:3, 3]
            if np.all(P[:, 2] > near):                       # convex: the hull of the projected points
                uv = np.stack([view['fx'] * P[:, 0] / P[:, 2] + view['cx'], view['fy'] * P[:, 1] / P[:, 2] + view['cy']], 1)
                cv2.fillConvexPoly(mask, cv2.convexHull(np.round(uv).astype(np.int32)), 255)
    return mask > 0, skipped


class Positions:
    """Groups of a positions file and the per-reset draw (group, point name, grasp point)."""

    def __init__(self, path):
        with open(path, encoding='utf-8') as f:
            cfg = yaml.safe_load(f)
        self.path = path
        self.train_box = cfg['train_box']
        self.filter_box = cfg['filter_box']
        self.view = cfg.get('view')
        self.groups = {}
        self.points = {}                       # point name -> (group, pos, reach)
        for g, d in cfg['groups'].items():
            motions = list(d.get('motions', MOTIONS))
            bad = set(motions) - set(MOTIONS)
            if bad:
                raise ValueError(f'{path}: group {g}: unknown motions {sorted(bad)} (one of {MOTIONS})')
            if ('box' in d) == ('points' in d):
                raise ValueError(f'{path}: group {g} needs box or points (one of them)')
            pts = {}
            for n, pd in (d.get('points') or {}).items():
                if n in self.points:
                    raise ValueError(f'{path}: point {n} in groups {self.points[n][0]} and {g}')
                pos = [float(v) for v in pd['pos']]
                if len(pos) != 3:
                    raise ValueError(f'{path}: point {n}: pos needs 3 values')
                pts[n] = pos
                self.points[n] = (g, pos, pd.get('reach'))
            self.groups[g] = {'desc': d.get('desc', ''), 'motions': motions, 'box': d.get('box'),
                              'points': pts, 'jitter': float(d.get('jitter', 0.0)), 'reach': d.get('reach')}
        self._order = {}                       # group -> point names left in this round
        self._round = {}
        self._turn = 0                         # draws so far from a group list (round robin)

    def allowed(self, group, motion):
        return motion in self.groups[group]['motions']

    def draw(self, groups, point, motion, seed, k):
        """(group, name, grasp point, jitter) for reset number k. point: a point name (used as is) or ''. groups: the
        group names to take turns over (only those that allow motion)."""
        if point:
            if point not in self.points:
                raise ValueError(f'drone_point {point!r} is not in {self.path}')
            g, pos, _ = self.points[point]
            if not self.allowed(g, motion):
                raise ValueError(f'drone_point {point} (group {g}) allows {self.groups[g]["motions"]}, not {motion}')
            return g, point, list(pos), self._jitter(g, seed, k)
        unknown = [g for g in groups if g not in self.groups]
        if unknown:
            raise ValueError(f'drone_groups {unknown} not in {self.path} (groups {sorted(self.groups)})')
        ok = [g for g in groups if self.allowed(g, motion)]
        if not ok:
            raise ValueError(f'none of drone_groups {list(groups)} allows the drone motion {motion} '
                             f'({ {g: self.groups[g]["motions"] for g in groups} })')
        g = ok[self._turn % len(ok)]
        self._turn += 1
        d = self.groups[g]
        if d['box'] is not None:
            lo, hi = d['box']
            rng = random.Random(f'box/{seed}/{k}')
            return g, f'{g}_box', [rng.uniform(a, b) for a, b in zip(lo, hi)], [0.0, 0.0, 0.0]
        if not self._order.get(g):
            r = self._round.get(g, 0)
            names = sorted(d['points'])
            random.Random(f'order/{seed}/{g}/{r}').shuffle(names)
            self._order[g], self._round[g] = names, r + 1
        name = self._order[g].pop(0)
        return g, name, list(d['points'][name]), self._jitter(g, seed, k)

    def _jitter(self, group, seed, k):
        j = self.groups[group]['jitter']
        if j <= 0.0:
            return [0.0, 0.0, 0.0]
        rng = random.Random(f'jitter/{seed}/{k}')
        return [rng.uniform(-j, j) for _ in range(3)]

    def labels(self, grasp, name=None):
        """Labels of a grasp point: distance from the training box, inside the filter box, the reach map label of a
        named point (a box group: its group label)."""
        reach = None
        if name in self.points:
            reach = self.points[name][2]
        elif name and name.endswith('_box'):
            reach = self.groups[name[:-4]].get('reach')
        return {'train_box_dist': round(box_distance(grasp, self.train_box), 4),
                'in_filter_box': in_box(grasp, self.filter_box), 'reach': reach}


def draw_yaw_deg(spec, seed, k):
    """Drone yaw [deg] relative to the base heading: spec [v] = v, [lo, hi] = uniform (seed 'yaw/<seed>/<k>')."""
    spec = [float(v) for v in spec]
    if len(spec) == 1:
        return spec[0]
    if len(spec) != 2 or spec[0] > spec[1]:
        raise ValueError(f'drone_yaw_deg must be [value] or [low, high] with low <= high: {spec}')
    return random.Random(f'yaw/{seed}/{k}').uniform(spec[0], spec[1])
