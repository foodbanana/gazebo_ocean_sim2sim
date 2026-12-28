#!/usr/bin/env python3
"""Offline checks of the tag follow (no simulation): frames, detection pose, filter, follow target.

  F1 camera chain: a plate pose put in front of the camera, the detector-frame pose computed from it, back to the world
     with camera.tag_in_world = the same pose
  F2 synthetic image: the real plate texture (ocean_sim2sim_description meshes/apriltag) warped into a 640 x 480
     image with the config camera, from the nominal hover point (1.2 m) and tilted drones; pupil-apriltags detects id 0
     and tag_in_world gives the plate pose (position < 1 cm, heading < 1 deg, tilt < 2 deg)
  F3 filter: boat drifting 0.11 m/s + turning 0.5 deg/s + wave surge 5 cm at 0.2 Hz, measurements 30 Hz with 1 cm /
     1 deg noise, 60 ms processing delay: velocity and yaw rate estimates, latency compensation by peek
  F4 follow target: offset rotated with the heading, feedforward = velocity of the offset point, sweep (y) and sweep_x
     speed / range,
     tag lost -> predict -> hold -> catch-up limited to slew_speed
Run: ros2 run ocean_sim2sim_follow check_follow.py   (venv with pupil-apriltags for F2)
"""
import math
import os
import sys

import numpy as np
from ament_index_python.packages import get_package_share_directory

from ocean_sim2sim_follow import camera as camlib
from ocean_sim2sim_follow.follow import Follower, triangle
from ocean_sim2sim_follow.tagfilter import TagFilter

RESULTS = []


def check(name, ok, msg):
    RESULTS.append((name, bool(ok)))
    print(f'[{"PASS" if ok else "FAIL"}] {name}: {msg}', flush=True)


def rot_x(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[1.0, 0.0, 0.0], [0.0, c, -s], [0.0, s, c]])


def scene(drone_rpy_deg, boat_yaw_deg=10.0):
    """Drone at the nominal hover point (robot base (0.60, 0, 0.738)), plate on its post at the bow (robot base
    (0.90, 0, 0.40), wamv_with_arm.urdf.xacro apriltag_xyz / apriltag_stand)."""
    yaw = math.radians(boat_yaw_deg)
    Rb = camlib.rot_z(yaw)
    p_plate = np.array([3.0, -2.0, 1.30])
    p_base = p_plate + Rb @ np.array([-0.90, 0.0, -0.40])
    p_drone = p_base + Rb @ np.array([0.60, 0.0, 0.738])
    r, p, y = (math.radians(v) for v in drone_rpy_deg)
    R_drone = camlib.rot_z(yaw + y) @ camlib.rot_y(p) @ rot_x(r)
    return p_plate, Rb, p_drone, R_drone


def detector_pose(p_plate, R_plate, p_drone, R_drone, cam):
    """What the detector should return: tag pose in the optical frame."""
    R_bo, t_bo = camlib.T_body_optical(cam)
    R_wo = R_drone @ R_bo
    p_wo = p_drone + R_drone @ t_bo
    return R_wo.T @ R_plate @ camlib.R_PLATE_TAG, R_wo.T @ (p_plate - p_wo)


def f1(cfg):
    cam = cfg['camera']
    p_plate, Rb, p_drone, R_drone = scene((5.0, -12.0, 3.0))
    R_ot, t_ot = detector_pose(p_plate, Rb, p_drone, R_drone, cam)
    p, R = camlib.tag_in_world(p_drone, R_drone, R_ot, t_ot, cam)
    e = float(np.linalg.norm(p - p_plate)), float(np.abs(R - Rb).max())
    look = (R_drone @ camlib.T_body_optical(cam)[0])[:, 2]
    check('F1 camera chain', e[0] < 1e-9 and e[1] < 1e-9 and t_ot[2] > 0,
          f'position error {e[0]:.1e} m, rotation error {e[1]:.1e}; tag {t_ot[2]:.3f} m in front of the camera, '
          f'optical axis {math.degrees(math.acos(-look[2])):.1f} deg from down')


def render(cam, tex, p_plate, R_plate, p_drone, R_drone, edge):
    import cv2
    fx, fy, cx, cy = camlib.intrinsics(cam)
    R_bo, t_bo = camlib.T_body_optical(cam)
    R_wo = R_drone @ R_bo
    p_wo = p_drone + R_drone @ t_bo
    n = tex.shape[0]
    src, dst = [], []
    for u, v in ((0, 0), (n, 0), (n, n), (0, n)):
        xp, yp = (0.5 - v / n) * edge, (0.5 - u / n) * edge   # image top = plate +x, image right = plate -y
        c = R_wo.T @ (p_plate + R_plate @ np.array([xp, yp, 0.0]) - p_wo)
        src.append([u, v])
        dst.append([fx * c[0] / c[2] + cx, fy * c[1] / c[2] + cy])
    H = cv2.getPerspectiveTransform(np.float32(src), np.float32(dst))
    img = np.full((int(cam['height']), int(cam['width'])), 120, np.uint8)
    warped = cv2.warpPerspective(tex, H, (img.shape[1], img.shape[0]), flags=cv2.INTER_AREA,
                                 borderMode=cv2.BORDER_CONSTANT, borderValue=0)
    mask = cv2.warpPerspective(np.full_like(tex, 255), H, (img.shape[1], img.shape[0]), flags=cv2.INTER_NEAREST)
    img[mask > 0] = warped[mask > 0]
    return img


def f2(cfg):
    try:
        import cv2
        import pupil_apriltags
    except ModuleNotFoundError as e:
        check('F2 synthetic detection', False, f'{e} (venv with pupil-apriltags)')
        return
    cam, tag = cfg['camera'], cfg['tag']
    path = os.path.join(get_package_share_directory('ocean_sim2sim_description'), 'meshes', 'apriltag',
                        f'{tag["family"]}_{int(tag["id"]):05d}.png')
    tex = cv2.imread(path, cv2.IMREAD_GRAYSCALE)
    d = cfg['detector']
    det = pupil_apriltags.Detector(families=tag['family'], nthreads=1, quad_decimate=float(d['quad_decimate']),
                                   refine_edges=1, decode_sharpening=float(d['decode_sharpening']))
    edge = float(tag['size']) * 10.0 / 8.0
    worst = [0.0, 0.0, 0.0]
    ok, lines = True, []
    for rpy in ((0, 0, 0), (0, 18, 0), (0, -18, 0), (15, 0, 0), (0, 10, 25)):
        p_plate, Rb, p_drone, R_drone = scene(rpy)
        img = render(cam, tex, p_plate, Rb, p_drone, R_drone, edge)
        ds = [x for x in det.detect(img, estimate_tag_pose=True, camera_params=camlib.intrinsics(cam),
                                    tag_size=float(tag['size'])) if x.tag_id == int(tag['id'])]
        if not ds:
            ok = False
            lines.append(f'drone rpy {rpy}: not detected')
            continue
        x = ds[0]
        p, R = camlib.tag_in_world(p_drone, R_drone, x.pose_R, x.pose_t, cam)
        ep = float(np.linalg.norm(p - p_plate))
        ey = abs(math.degrees(camlib.wrap(camlib.yaw_of(R) - camlib.yaw_of(Rb))))
        et = math.degrees(math.acos(max(-1.0, min(1.0, R[2, 2]))))
        side = float(np.mean(np.linalg.norm(np.roll(x.corners, 1, axis=0) - x.corners, axis=1)))
        worst = [max(worst[0], ep), max(worst[1], ey), max(worst[2], et)]
        ok &= ep < 0.01 and ey < 1.0 and et < 2.0
        lines.append(f'drone rpy {rpy}: margin {x.decision_margin:.0f}, side {side:.0f} px, centre '
                     f'({x.center[0]:.0f}, {x.center[1]:.0f}), error {ep * 1000:.1f} mm / heading {ey:.2f} deg / '
                     f'tilt {et:.2f} deg')
    check('F2 synthetic detection', ok, f'worst {worst[0] * 1000:.1f} mm, {worst[1]:.2f} deg, tilt {worst[2]:.2f} deg\n    '
          + '\n    '.join(lines))


def boat(t):
    """Drifting, turning boat (plate) with a wave surge."""
    v = np.array([0.11, 0.03])
    yaw = math.radians(10.0) + math.radians(0.5) * t
    surge = 0.05 * math.sin(2 * math.pi * 0.2 * t)
    p = np.array([1.0, 2.0]) + v * t + surge * np.array([math.cos(yaw), math.sin(yaw)])
    vel = v + 0.05 * 2 * math.pi * 0.2 * math.cos(2 * math.pi * 0.2 * t) * np.array([math.cos(yaw), math.sin(yaw)])
    return p, yaw, vel


def f3(cfg):
    rng = np.random.default_rng(1)
    kf = TagFilter(cfg['filter'])
    errs, verr, rerr, lag_err, nolag_err = [], [], [], [], []
    for k in range(int(60 * 30)):
        t = k / 30.0
        p, yaw, vel = boat(t)
        z = [p[0] + rng.normal(0, 0.01), p[1] + rng.normal(0, 0.01), yaw + math.radians(rng.normal(0, 1.0))]
        kf.update(t, z, 1.3)
        now = t + 0.06                                       # processing delay
        if t > 10:
            x = kf.peek(now)
            pn, yn, vn = boat(now)
            errs.append(np.linalg.norm(x[:2] - pn))
            nolag_err.append(np.linalg.norm(kf.x[:2] - pn))
            verr.append(np.linalg.norm(x[3:5] - vn))
            rerr.append(abs(x[5] - math.radians(0.5)))
    rms = lambda a: float(np.sqrt(np.mean(np.square(a))))  # noqa: E731
    ok = rms(errs) < 0.009 and rms(errs) < rms(nolag_err) and rms(verr) < 0.03 and math.degrees(rms(rerr)) < 0.4
    check('F3 filter', ok, f'position RMS {rms(errs) * 1000:.1f} mm at now (60 ms after the frame; without peek '
          f'{rms(nolag_err) * 1000:.1f} mm), velocity RMS {rms(verr) * 100:.1f} cm/s, yaw rate RMS '
          f'{math.degrees(rms(rerr)):.2f} deg/s, outliers {kf.n_outliers}')


def f4(cfg):
    fc = dict(cfg['follow'])
    f = Follower(fc, cfg['filter'])
    off = [1.05, 0.0]
    f.command({'mode': 'hold', 'offset_tag': off, 'yaw_offset': 0.0, 'z': 2.0, 'p_start': [2.05, 2.0, 2.0],
               'yaw_start': 0.0}, 0.0)
    # boat turning 10 deg/s at the origin, moving +y 0.1 m/s
    def plate(t):
        return np.array([0.0, 0.1 * t, 1.3]), math.radians(10.0) * t
    out = []
    for k in range(int(10 * 30)):
        t = k / 30.0
        p, yaw = plate(t)
        f.on_detection(t, p, yaw)
        out.append((t, f.setpoint(t)))
    sp = out[-1][1]
    t = out[-1][0]
    p, yaw = plate(t)
    want = p[:2] + 1.05 * np.array([math.cos(yaw), math.sin(yaw)])
    v_want = np.array([0.0, 0.1]) + math.radians(10.0) * 1.05 * np.array([-math.sin(yaw), math.cos(yaw)])
    e_p = float(np.linalg.norm(np.array(sp['p'][:2]) - want))
    e_v = float(np.linalg.norm(np.array(sp['v'][:2]) - v_want))
    first = next(s for _, s in out if s is not None)
    jumps = [np.linalg.norm(np.array(b['p'][:2]) - np.array(a['p'][:2])) * 30.0
             for (_, a), (_, b) in zip(out, out[1:]) if a is not None and b is not None]
    ok_hold = e_p < 0.01 and e_v < 0.02 and sp['state'] == 'follow' and abs(sp['p'][2] - 2.0) < 1e-9
    check('F4a follow hold', ok_hold, f'after 10 s: target error {e_p * 1000:.1f} mm, feedforward error {e_v * 100:.2f} cm/s, '
          f'z {sp["p"][2]}, first setpoint at {first["t"]:.3f} s ({first["state"]}, slewing {first["slewing"]}), '
          f'max target speed {max(jumps):.2f} m/s')
    # sweep along tag y, boat still
    f = Follower(fc, cfg['filter'])
    f.command({'mode': 'sweep', 'offset_tag': off, 'z': 2.0, 'sweep': {'speed': 0.1, 'amplitude': 0.15}}, 0.0)
    ys, vs = [], []
    for k in range(int(12 * 30)):
        t = k / 30.0
        f.on_detection(t, np.array([0.0, 0.0, 1.3]), 0.0)
        s = f.setpoint(t)
        if s is not None and t > 0.5:
            ys.append(s['p'][1])
            vs.append(abs(s['v'][1]))
    s_ok = abs(max(ys) - 0.15) < 0.01 and abs(min(ys) + 0.15) < 0.01 and abs(np.median(vs) - 0.1) < 0.01
    check('F4b sweep', s_ok, f'y range {min(ys):.3f} .. {max(ys):.3f} m, median |v| {np.median(vs):.3f} m/s; '
          f'triangle(0.3, 0.15) = {triangle(0.3, 0.15)}')
    # sweep_x (front-back) with the config values, boat still
    f = Follower(fc, cfg['filter'])
    f.command({'mode': 'sweep_x', 'offset_tag': off, 'z': 2.0}, 0.0)
    amp_x, spd_x = float(fc['sweep_x']['amplitude']), float(fc['sweep_x']['speed'])
    xs, ys_x, vxs = [], [], []
    for k in range(int(12 * 30)):
        t = k / 30.0
        f.on_detection(t, np.array([0.0, 0.0, 1.3]), 0.0)
        s = f.setpoint(t)
        if s is not None and t > 0.5:
            xs.append(s['p'][0] - off[0])
            ys_x.append(s['p'][1] - off[1])
            vxs.append(abs(s['v'][0]))
    sx_ok = (abs(max(xs) - amp_x) < 0.01 and abs(min(xs) + amp_x) < 0.01 and max(map(abs, ys_x)) < 1e-6
             and abs(np.median(vxs) - spd_x) < 0.01)
    check('F4d sweep_x', sx_ok, f'x - offset range {min(xs):.3f} .. {max(xs):.3f} m (config +-{amp_x}), y - offset max '
          f'{max(map(abs, ys_x)):.1e} m, median |vx| {np.median(vxs):.3f} m/s (config {spd_x})')
    # lost -> predict -> hold -> catch-up
    f = Follower(fc, cfg['filter'])
    f.command({'mode': 'hold', 'offset_tag': off, 'z': 2.0}, 0.0)
    states, held, after = [], None, []
    for k in range(int(12 * 30)):
        t = k / 30.0
        p = np.array([0.2 * t, 0.0, 1.3])                       # boat 0.2 m/s along x
        if not (3.0 <= t < 6.0):
            f.on_detection(t, p, 0.0)
        s = f.setpoint(t)
        states.append((round(t, 3), s and s['state']))
        if s and s['state'] == 'hold' and held is None:
            held = (t, s['p'][0])
        if t >= 6.0 and s:
            after.append((t, s['p'][0], s['slewing']))
    seq = [st for _, st in states]
    t_pred = next(t for t, st in states if st == 'predict')
    t_hold = next(t for t, st in states if st == 'hold')
    speed = max((b[1] - a[1]) * 30.0 for a, b in zip(after, after[1:]))
    caught = next((t for t, x, sl in after if not sl), None)
    ok_lost = (3.05 < t_pred < 3.2 and abs(t_hold - (3.0 - 1 / 30.0 + float(fc['predict_timeout']))) < 0.05
               and held is not None and speed <= 0.2 + float(fc['slew_speed']) + 0.01 and caught is not None
               and 'follow' in seq[-5:])
    check('F4c tag lost', ok_lost, f'predict from {t_pred:.2f} s, hold from {t_hold:.2f} s at x {held and held[1]:.3f}, '
          f'tag back at 6.00 s: max target speed {speed:.2f} m/s (boat 0.2 + slew {fc["slew_speed"]}), caught up at '
          f'{caught and round(caught, 2)} s, counts {f.counts}')


def main():
    cfg = camlib.load_config(sys.argv[1] if len(sys.argv) > 1 else os.path.join(
        get_package_share_directory('ocean_sim2sim_follow'), 'config', 'tag_follow.yaml'))
    f1(cfg)
    f2(cfg)
    f3(cfg)
    f4(cfg)
    n_ok = sum(ok for _, ok in RESULTS)
    print(f'{n_ok}/{len(RESULTS)} passed')
    return 0 if n_ok == len(RESULTS) else 1


if __name__ == '__main__':
    sys.exit(main())
