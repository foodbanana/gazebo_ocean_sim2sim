"""Check the drone start positions of an arm preset (offline: no Gazebo, no ROS graph).

    ros2 run ocean_sim2sim_interface check_drone_positions [--arm rb10] [--drone D] [--reach-map maps.npz]

For every named point of the positions file (and --box-samples draws of each box group), with the drone yaw over the
scene's drone_yaw_deg range (7 values):
  - distance of the grasp point from the training box, inside the safety filter box or not
  - reach: the label in the file; with --reach-map (drone_grasp_rl outputs/reach_map/<name>/maps.npz, made by its
    scripts/reach_map.py) the map's voxel too, a different label fails (update the file)
  - visible: the drone marker in the wrist camera view at the start pose (init_pose, gripper open): Isaac v2 view test
    + the gripper in front of the camera (occluder_mask, from the URDF visuals) + view min_marker_px. Column px:
    shortest marker edge in the image [px], visible "g": hidden behind the gripper at some yaw
  - clearance: the smallest distance between the drone's collision shapes (hull meshes, propeller disks) and the arm,
    gripper, camera and boat collision shapes of robot_description at the start pose [m], at least --margin
and the group's rule (positions file "rule"):
  train              box group = the training box (labels only)
  reach_visible      outside the training box, inside the filter box, reach true, visible at every yaw
  filter_out_visible outside the filter box, visible at every yaw
  not_visible        not visible at any yaw
Exit code 1 if any check fails. The URDF comes from the bringup launch presets (same xacro arguments as the launch).
"""
import argparse
import importlib.util
import math
import os
import random
import subprocess
import sys
import xml.etree.ElementTree as ET

import numpy as np
import yaml
from ament_index_python.packages import get_package_share_directory
from scipy.spatial import cKDTree

from ocean_sim2sim_interface.drone_positions import (Positions, body_from_grasp, load_stl, marker_from_sdf, marker_view,
                                                     occluder_mask, resolve_package_uri, resolve_positions_file, rot_z,
                                                     rpy_matrix)
from ocean_sim2sim_interface.kinematics import Chain

SPACING = 0.01            # [m] surface sample spacing of the collision shapes
CAP = 1.0                 # [m] clearances are searched up to this (more = reported as CAP)


# ---------------------------------------------------------------- collision shape surface samples
def sample_triangles(tri, rng):
    a, b, c = tri[:, 0], tri[:, 1], tri[:, 2]
    area = 0.5 * np.linalg.norm(np.cross(b - a, c - a), axis=1)
    k = np.ceil(area / SPACING ** 2).astype(int)
    idx = np.repeat(np.arange(len(tri)), k)
    r1, r2 = rng.random(len(idx)), rng.random(len(idx))
    flip = r1 + r2 > 1
    r1[flip], r2[flip] = 1 - r1[flip], 1 - r2[flip]
    pts = a[idx] + r1[:, None] * (b - a)[idx] + r2[:, None] * (c - a)[idx]
    return np.vstack([pts, tri.reshape(-1, 3)])


def sample_box(size):
    sx, sy, sz = (float(v) for v in size)
    out = []
    for ax, (u, v, w) in enumerate([(sy, sz, sx), (sx, sz, sy), (sx, sy, sz)]):
        gu = np.linspace(-u / 2, u / 2, max(2, int(u / SPACING) + 1))
        gv = np.linspace(-v / 2, v / 2, max(2, int(v / SPACING) + 1))
        U, V = np.meshgrid(gu, gv)
        for s in (-w / 2, w / 2):
            P = np.zeros((U.size, 3))
            o = [i for i in range(3) if i != ax]
            P[:, o[0]], P[:, o[1]], P[:, ax] = U.ravel(), V.ravel(), s
            out.append(P)
    return np.vstack(out)


def sample_cylinder(r, length):
    n = max(8, int(2 * math.pi * r / SPACING))
    th = np.linspace(0, 2 * math.pi, n, endpoint=False)
    zs = np.linspace(-length / 2, length / 2, max(2, int(length / SPACING) + 1))
    side = np.array([[r * math.cos(t), r * math.sin(t), z] for z in zs for t in th])
    caps = []
    for rr in np.arange(0.0, r + 1e-9, SPACING):
        m = max(1, int(2 * math.pi * rr / SPACING))
        for t in np.linspace(0, 2 * math.pi, m, endpoint=False):
            caps += [[rr * math.cos(t), rr * math.sin(t), -length / 2], [rr * math.cos(t), rr * math.sin(t), length / 2]]
    return np.vstack([side, np.array(caps)])


def sample_geometry(g, resolve, rng):
    """Surface points of a URDF / SDF geometry element (its own frame)."""
    if g.tag == 'mesh' or g.find('mesh') is not None:
        m = g if g.tag == 'mesh' else g.find('mesh')
        uri = m.get('filename') or m.findtext('uri')
        scale = [float(v) for v in (m.get('scale') or m.findtext('scale') or '1 1 1').split()]
        if not uri.lower().endswith('.stl'):
            raise RuntimeError(f'collision mesh {uri}: only STL is read')
        return sample_triangles(load_stl(resolve(uri)) * np.array(scale), rng)     # scale first: mm meshes
    box = g if g.tag == 'box' else g.find('box')
    if box is not None:
        return sample_box((box.get('size') or box.findtext('size')).split())
    cyl = g if g.tag == 'cylinder' else g.find('cylinder')
    if cyl is not None:
        return sample_cylinder(float(cyl.get('radius') or cyl.findtext('radius')),
                               float(cyl.get('length') or cyl.findtext('length')))
    sph = g if g.tag == 'sphere' else g.find('sphere')
    if sph is not None:
        r = float(sph.get('radius') or sph.findtext('radius'))
        v = np.random.default_rng(0).normal(size=(max(50, int(4 * math.pi * r * r / SPACING ** 2)), 3))
        return r * v / np.linalg.norm(v, axis=1, keepdims=True)
    raise RuntimeError(f'unknown collision geometry {ET.tostring(g)[:80]}')


def robot_points(urdf, base_link, q, rng):
    """Collision surface points of robot_description at joint values q (dict) in base_link: (points, link names)."""
    root = ET.fromstring(urdf)
    children = {j.find('child').get('link') for j in root.findall('joint')}
    top = next(link.get('name') for link in root.findall('link') if link.get('name') not in children)

    def pose(link):
        c = Chain(urdf, top, link) if link != top else None
        return np.eye(4) if c is None else c.fk([q.get(j, 0.0) for j in c.joints])
    T_base_inv = np.linalg.inv(pose(base_link))
    pts, names = [], []
    for link in root.findall('link'):
        cols = link.findall('collision')
        if not cols:
            continue
        T = T_base_inv @ pose(link.get('name'))
        for col in cols:
            o = col.find('origin')
            To = np.eye(4)
            if o is not None:
                To[:3, :3] = rpy_matrix(*[float(v) for v in o.get('rpy', '0 0 0').split()])
                To[:3, 3] = [float(v) for v in o.get('xyz', '0 0 0').split()]
            P = sample_geometry(col.find('geometry')[0], resolve_package_uri, rng)
            M = T @ To
            pts.append(P @ M[:3, :3].T + M[:3, 3])
            names += [link.get('name')] * len(P)
    return np.vstack(pts), np.array(names)


def drone_points(sdf_path, rng):
    """Collision surface points of the drone model in its body frame (body link at the model origin)."""
    model_dir = os.path.dirname(sdf_path)
    root = ET.parse(sdf_path).getroot()
    model = root.find('model')

    def resolve(uri):
        if uri.startswith('model://'):
            return os.path.join(os.path.dirname(model_dir), uri[len('model://'):])
        return os.path.join(model_dir, uri)

    def pose_of(el):
        p = el.find('pose')
        T = np.eye(4)
        if p is not None:
            v = [float(x) for x in p.text.split()]
            T[:3, :3], T[:3, 3] = rpy_matrix(*v[3:6]), v[:3]
        return T
    pts = []
    for link in model.findall('link'):
        lp = link.find('pose')
        if lp is not None and lp.get('relative_to') not in (None, 'body', '__model__'):
            raise RuntimeError(f'{sdf_path}: link {link.get("name")} pose relative to {lp.get("relative_to")}')
        T = pose_of(link)
        for col in link.findall('collision'):
            M = T @ pose_of(col)
            P = sample_geometry(col.find('geometry'), resolve, rng)
            pts.append(P @ M[:3, :3].T + M[:3, 3])
    return np.vstack(pts)


# ---------------------------------------------------------------- scene of an arm preset
def launch_module():
    path = os.path.join(get_package_share_directory('ocean_sim2sim_bringup'), 'launch', 'wamv_arm.launch.py')
    spec = importlib.util.spec_from_file_location('wamv_arm_launch', path)
    m = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(m)
    return m


class Scene:
    def __init__(self, arm, drone, positions=None):
        L = launch_module()
        xargs, iface, _ = L.arm_preset(arm)
        self.drone = drone or L.ARMS[arm]['drone']
        self.drone_sdf, _, _ = L.drone_preset(self.drone)
        self.grasp_offset = L.DRONES[self.drone].get('grasp_offset', [0.0, 0.0, 0.0])
        with open(iface, encoding='utf-8') as f:
            sp = yaml.safe_load(f)['ocean_sim2sim_scene']['ros__parameters']
        self.base_link = sp.get('robot_base_link', 'robot_mount')
        self.q0 = dict(zip(sp['arm_joints'], sp['init_pose']))
        self.yaw_spec = [float(v) for v in sp.get('drone_yaw_deg', [0.0])]
        name = positions or sp.get('drone_positions_file', '')
        if not name:
            raise RuntimeError(f'{iface}: no drone_positions_file (and no --positions)')
        self.pos = Positions(resolve_positions_file(name))
        default_xacro = os.path.join(get_package_share_directory('ocean_sim2sim_description'), 'urdf',
                                     'wamv_with_arm.urdf.xacro')
        self.urdf = subprocess.run(['xacro', default_xacro] + xargs, check=True, capture_output=True, text=True).stdout
        cam = Chain(self.urdf, self.base_link, self.pos.view['camera_link'])
        self.T_cam = cam.fk([self.q0.get(j, 0.0) for j in cam.joints])
        self.q0[sp.get('gripper_joint', 'rh_r1_joint')] = float(sp.get('gripper_open', 0.0))     # open at the start
        self.mask, self.mask_skipped = occluder_mask(self.urdf, self.base_link, self.pos.view['camera_link'], self.q0,
                                                     self.pos.view)
        rng = np.random.default_rng(0)
        pts, names = robot_points(self.urdf, self.base_link, self.q0, rng)
        pts, k = np.unique(np.round(pts, 5), axis=0, return_index=True)       # mesh vertices repeat
        self.robot_pts, self.robot_names = pts, names[k]
        self.tree = cKDTree(self.robot_pts)
        self.drone_pts = np.unique(np.round(drone_points(self.drone_sdf, rng), 5), axis=0)
        with open(self.drone_sdf, encoding='utf-8') as f:
            self.marker = marker_from_sdf(f.read())
        lo, hi = (self.yaw_spec * 2)[:2] if len(self.yaw_spec) == 1 else self.yaw_spec
        self.yaws = sorted(set([lo, hi] + list(np.linspace(lo, hi, 7))))

    def evaluate(self, grasp, yaws=None):
        """Visibility and clearance of the drone with its grasp point at grasp over the yaws [deg]."""
        vis, clear, px, occl = [], [], [], []
        for yd in (self.yaws if yaws is None else yaws):
            y = math.radians(yd)
            body = body_from_grasp(grasp, y, self.grasp_offset)
            if self.marker is not None:
                mv = marker_view(self.T_cam, body, y, self.marker, self.pos.view, self.mask)
                vis.append(mv['visible'])
                occl.append(mv['occluded'])
                px.append(mv['marker_px'] if mv['inside_image'] else None)
            d, i = self.tree.query(self.drone_pts @ rot_z(y).T + body, distance_upper_bound=CAP, workers=-1)
            j = int(np.argmin(d))
            clear.append((float(d[j]), str(self.robot_names[i[j]])) if np.isfinite(d[j]) else (CAP, f'(over {CAP:g} m)'))
        c = min(clear)
        pxs = [v for v in px if v is not None]
        return {'visible_all': all(vis) if vis else None, 'visible_any': any(vis) if vis else None,
                'occluded_any': any(occl) if occl else None, 'marker_px_min': min(pxs) if pxs else None,
                'visible_share': None if not vis else round(sum(vis) / len(vis), 3),
                'clearance': round(c[0], 4), 'nearest': c[1]}


def reach_from_map(maps, p):
    idx = tuple(int(np.argmin(np.abs(maps[a] - v))) for a, v in zip('xyz', p))
    return bool(maps['reach'][idx])


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--arm', default='rb10')
    ap.add_argument('--drone', default='', help='drone preset (default: of the arm)')
    ap.add_argument('--positions', default='', help='positions file (default: drone_positions_file of the arm)')
    ap.add_argument('--reach-map', default='', help='drone_grasp_rl reach map maps.npz: check the reach labels')
    ap.add_argument('--margin', type=float, default=0.05, help='[m] smallest drone-robot clearance at the start pose')
    ap.add_argument('--box-samples', type=int, default=200, help='draws per box group')
    ap.add_argument('--save-mask', default='', help='write the gripper image mask of the start pose (PNG)')
    a = ap.parse_args()

    sc = Scene(a.arm, a.drone, a.positions)
    P = sc.pos
    maps = dict(np.load(a.reach_map)) if a.reach_map else None
    print(f'arm {a.arm}, drone {sc.drone}, grasp offset {sc.grasp_offset}, positions {P.path}')
    print(f'start pose camera ({sc.pos.view["camera_link"]}) at {np.round(sc.T_cam[:3, 3], 4).tolist()}, '
          f'yaws {[round(v, 1) for v in sc.yaws]} deg, clearance margin {a.margin} m, '
          f'robot collision samples {len(sc.robot_pts)}, drone {len(sc.drone_pts)}')
    print(f'gripper in the start pose image: {sc.mask.mean() * 100:.1f} % of the pixels'
          + (f' (skipped visuals: {sc.mask_skipped})' if sc.mask_skipped else ''))
    if a.save_mask:
        import cv2
        cv2.imwrite(a.save_mask, sc.mask.astype(np.uint8) * 255)
        print(f'mask saved: {a.save_mask}')
    if sc.marker is None:
        print('drone has no marker frame: visibility not checked (visible = None)')
    fails = []
    with open(P.path, encoding='utf-8') as f:
        rules = {g: d.get('rule', '') for g, d in yaml.safe_load(f)['groups'].items()}
    for g, d in P.groups.items():
        rule = rules[g]
        print(f'\n== group {g} ({rule}): {d["desc"]}  motions {d["motions"]}')
        if d['box'] is not None:
            rng = random.Random(f'check/{g}')
            lo, hi = d['box']
            draws = [[rng.uniform(x0, x1) for x0, x1 in zip(lo, hi)] for _ in range(a.box_samples)]
            ev = [sc.evaluate(p, [rng.uniform(sc.yaws[0], sc.yaws[-1])]) for p in draws]
            vis = [e['visible_all'] for e in ev if e['visible_all'] is not None]
            cmin = min(ev, key=lambda e: e['clearance'])
            reach = None if maps is None else sum(reach_from_map(maps, p) for p in draws) / len(draws)
            in_train = all(P.labels(p)['train_box_dist'] == 0.0 for p in draws)
            ok = cmin['clearance'] >= a.margin and (rule != 'train' or in_train)
            print(f'  box {lo} .. {hi}: {len(draws)} draws, visible {sum(vis)}/{len(vis)}, smallest clearance '
                  f'{cmin["clearance"]:.3f} m ({cmin["nearest"]}), in training box {in_train}'
                  + ('' if reach is None else f', reach map {reach * 100:.0f} %') + f'  {"ok" if ok else "FAIL"}')
            if not ok:
                fails.append(f'{g} box')
            continue
        print(f'  {"point":15s} {"grasp point":22s} {"box d":>6s} {"filter":6s} {"reach":5s} {"map":4s} '
              f'{"visible":8s} {"px":>5s} {"clear":>6s} nearest')
        for n, pos in d['points'].items():
            lab = P.labels(pos, n)
            ev = sc.evaluate(pos)
            mreach = None if maps is None else reach_from_map(maps, pos)
            why = []
            if ev['clearance'] < a.margin:
                why.append('clearance')
            if mreach is not None and lab['reach'] != mreach:
                why.append(f'reach label {lab["reach"]} != map {mreach}')
            if rule == 'reach_visible':
                if lab['train_box_dist'] == 0.0:
                    why.append('inside the training box')
                if not lab['in_filter_box']:
                    why.append('outside the filter box')
                if lab['reach'] is not True:
                    why.append('reach not true')
                if ev['visible_all'] is False:
                    why.append('not visible at every yaw')
            elif rule == 'filter_out_visible':
                if lab['in_filter_box']:
                    why.append('inside the filter box')
                if ev['visible_all'] is False:
                    why.append('not visible at every yaw')
            elif rule == 'not_visible':
                if ev['visible_any']:
                    why.append('visible at some yaw')
            elif rule:
                why.append(f'unknown rule {rule}')
            vis = '-' if ev['visible_share'] is None else f'{ev["visible_share"]:.2f}' + ('g' if ev['occluded_any'] else '')
            pxs = '-' if ev['marker_px_min'] is None else f'{ev["marker_px_min"]:.0f}'
            print(f'  {n:15s} {str([round(v, 3) for v in pos]):22s} {lab["train_box_dist"]:6.3f} '
                  f'{"in" if lab["in_filter_box"] else "OUT":6s} {str(lab["reach"]):5s} {str(mreach)[:4]:4s} '
                  f'{vis:8s} {pxs:>5s} {ev["clearance"]:6.3f} {ev["nearest"]:14s} {"ok" if not why else "FAIL " + ", ".join(why)}')
            if why:
                fails.append(n)
    print(f'\n{"PASS" if not fails else "FAIL: " + ", ".join(fails)}')
    sys.exit(1 if fails else 0)


if __name__ == '__main__':
    main()
