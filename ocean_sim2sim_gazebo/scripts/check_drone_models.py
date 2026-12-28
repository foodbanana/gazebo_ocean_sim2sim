#!/usr/bin/env python3
"""Check the SPRY+ drone models (models/spry_plus, models/spry_plus_aruco) in gz-sim, without ROS.

  1. gz sdf -k of each model
  2. rest: the drone (plugins stripped) dropped from 0.15 m onto a ground plane in a world with the sim2sim physics
     (DART + bullet collision detector, 240 Hz, friction 1) must come to rest like in Isaac Lab
     (drone_grasp_rl scripts/check_drones.py): origin 49.0 mm above the ground, level (+-1 mm, +-0.3 deg)
  3. ArUco (spry_plus_aruco): the static drone is rendered by cameras below it (the wrist camera intrinsics: 640 x 480,
     hfov 79.3 deg) from several view directions and distances. OpenCV must find DICT_4X4_50 id 0 in every image, and
     its four corners (in OpenCV order) must lie where the model's corners project: the bent corner rectangle
     (29.67 x 30.00 mm) in the model frame aruco_0_frame, within 1 px on average. This checks the texture, its
     orientation (image top = drone front; a turned texture moves every corner by a side length) and the frame.
     The solvePnP (IPPE) pose error is printed for information: from straight below a single small marker gives a
     poorly determined tilt (several deg), which is the method, not the model. The view 45 deg from the side (across
     the bend) is information only: there the bent edges are curves in the image and the detector's straight-line
     corners are off by ~3 px (the real sticker does the same; drone_grasp_rl README: a 5 cm sticker fails there).

Needs Gazebo Harmonic on PATH (ROS 2 Jazzy sourced) and python3-opencv (cv2.aruco). Writes only to a temporary folder
(--keep keeps it, with the camera images), and the worlds run in their own transport partition (GZ_PARTITION), so a
running simulation is not disturbed.

  python3 ocean_sim2sim_gazebo/scripts/check_drone_models.py [--keep]
  ros2 run ocean_sim2sim_gazebo check_drone_models.py [--keep]      # installed copy
"""
import argparse
import contextlib
import math
import os
import re
import shutil
import subprocess
import sys
import tempfile
import time
from pathlib import Path

import cv2
import numpy as np


def models_dir():
    """models/ of the source tree (scripts/..) or of the installed package (ros2 run)."""
    src = Path(__file__).resolve().parents[1] / 'models'
    if (src / 'spry_plus').is_dir():
        return src
    from ament_index_python.packages import get_package_share_directory
    return Path(get_package_share_directory('ocean_sim2sim_gazebo')) / 'models'


MODELS_DIR = models_dir()
REST = {'spry_plus': 49.0, 'spry_plus_aruco': 49.0}     # Isaac Lab resting origin height [mm], level
TOL_MM, TOL_DEG, SETTLE_S = 1.0, 0.3, 30
MARKER_MODEL = 'spry_plus_aruco'
MARKER_FRAME = 'aruco_0_frame'
MARKER_ID = 0
CORNERS_XY = (0.02967, 0.03000)        # [m] bent sticker: black corner rectangle along marker x (body y), y (body x)
CAM_W, CAM_H, CAM_HFOV = 640, 480, 1.3843
# view: (angle from straight up [deg], azimuth of the camera around the marker [deg, 0 = in front of the drone],
#        distance [m])
VIEWS = [(0, 0, 0.15), (0, 0, 0.20), (0, 0, 0.25), (30, 0, 0.15), (30, 90, 0.15), (30, 180, 0.15), (30, 270, 0.15),
         (45, 0, 0.15), (45, 90, 0.15)]
INFO_VIEWS = {(45, 90, 0.15)}          # across the bend: corners judged for information only (docstring)
DRONE_Z = 1.0
PX_MEAN_TOL, PX_MAX_TOL = 1.0, 1.5    # [px] detected vs projected model corners
R_SENSOR_OPTICAL = np.array([[0.0, 0.0, 1.0], [-1.0, 0.0, 0.0], [0.0, -1.0, 0.0]])  # optical axes in the sensor frame

PHYSICS = """<physics name="240hz" type="dart"><max_step_size>0.004166666666666667</max_step_size>
    <real_time_factor>0</real_time_factor><dart><collision_detector>bullet</collision_detector></dart></physics>
  <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
  <plugin filename="gz-sim-scene-broadcaster-system" name="gz::sim::systems::SceneBroadcaster"/>"""
REST_WORLD = """<?xml version="1.0"?>
<sdf version="1.9"><world name="drone_rest">
  {physics}
  <model name="ground"><static>true</static><link name="link">
    <collision name="c"><geometry><plane><normal>0 0 1</normal><size>20 20</size></plane></geometry>
      <surface><friction><ode><mu>1</mu><mu2>1</mu2></ode></friction></surface></collision></link></model>
{includes}
</world></sdf>
"""
MARKER_WORLD = """<?xml version="1.0"?>
<sdf version="1.9"><world name="drone_marker">
  {physics}
  <plugin filename="gz-sim-sensors-system" name="gz::sim::systems::Sensors"><render_engine>ogre2</render_engine></plugin>
  <scene><ambient>0.9 0.9 0.9 1</ambient><background>0.5 0.6 0.7 1</background><shadows>false</shadows></scene>
  <light type="directional" name="from_below"><direction>0.2 0.1 1</direction><diffuse>0.6 0.6 0.6 1</diffuse>
    <specular>0 0 0 1</specular><cast_shadows>false</cast_shadows></light>
  <include><uri>model://{drone}</uri><pose>0 0 {z} 0 0 0</pose></include>
{cameras}
</world></sdf>
"""
CAMERA = """  <model name="cam{i}"><static>true</static><pose>{pose}</pose><link name="link">
    <sensor name="cam{i}" type="camera"><always_on>true</always_on><update_rate>4</update_rate><topic>check/cam{i}</topic>
      <camera><horizontal_fov>{hfov}</horizontal_fov><image><width>{w}</width><height>{h}</height><format>R8G8B8</format></image>
        <clip><near>0.02</near><far>5</far></clip><save enabled="true"><path>{path}</path></save></camera>
    </sensor></link></model>"""


def run(cmd, env, **kw):
    return subprocess.run(cmd, env=env, capture_output=True, text=True, **kw)


def rpy_matrix(r, p, y):
    cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(y), math.sin(y)
    return np.array([[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                     [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
                     [-sp, cp * sr, cp * cr]])


def matrix_rpy(R):
    p = math.asin(max(-1.0, min(1.0, -R[2, 0])))
    return math.atan2(R[2, 1], R[2, 2]), p, math.atan2(R[1, 0], R[0, 0])


def bare_model(src: Path, dst_root: Path, name: str, static=False):
    """Copy of the model folder without its plugins (they need the sim2sim workspace), under a new name."""
    d = dst_root / name
    shutil.copytree(src, d)
    s = (src / 'model.sdf').read_text()
    s = re.sub(r'\s*<!--.*?-->', '', s, flags=re.S)
    s = re.sub(r'\s*<plugin .*?</plugin>', '', s, flags=re.S)
    s = s.replace(f'<model name="{src.name}">', f'<model name="{name}">' + ('<static>true</static>' if static else ''))
    s = s.replace(f'model://{src.name}/', f'model://{name}/')
    (d / 'model.sdf').write_text(s)
    (d / 'model.config').write_text(
        f'<?xml version="1.0"?><model><name>{name}</name><sdf version="1.9">model.sdf</sdf></model>')
    return d


def poses(text: str):
    """gz topic -e of dynamic_pose/info -> (sim time [s], {model: (z [mm], roll, pitch [deg])})."""
    t = re.search(r'\bsec: (\d+)', text)
    out = {}
    for blk in text.split('pose {')[1:]:
        m = re.search(r'name: "([^"]+)"', blk)
        if not m:
            continue

        def g(sec, a, blk=blk):
            b = re.search(sec + r' \{(.*?)\}', blk, re.S)
            if not b:
                return 1.0 if (sec == 'orientation' and a == 'w') else 0.0
            v = re.search(rf'\b{a}: ([-\d.e]+)', b.group(1))
            return float(v.group(1)) if v else 0.0

        x, y, z, w = (g('orientation', a) for a in 'xyzw')
        pitch = math.degrees(math.asin(max(-1.0, min(1.0, 2 * (w * y - z * x)))))
        roll = math.degrees(math.atan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y)))
        out[m.group(1)] = (g('position', 'z') * 1000, roll, pitch)
    return (int(t.group(1)) if t else 0), out


def server(world: Path, env, log: Path, rendering=False):
    cmd = ['gz', 'sim', '-s', '-r', '-v', '1'] + (['--headless-rendering'] if rendering else []) + [str(world)]
    return subprocess.Popen(cmd, env=env, stdout=open(log, 'w'), stderr=subprocess.STDOUT, start_new_session=True)


def stop(proc):
    for sig in (15, 9):
        with contextlib.suppress(ProcessLookupError):
            os.killpg(proc.pid, sig)
        try:
            proc.wait(10)
            return
        except subprocess.TimeoutExpired:
            pass


def check_rest(tmp, env, results):
    includes = []
    for i, name in enumerate(REST):
        bare_model(MODELS_DIR / name, tmp, f'{name}_rest')
        includes.append(f'  <include><uri>model://{name}_rest</uri><pose>0 {i * 0.9} 0.15 0 0 0</pose></include>')
    world = tmp / 'rest.sdf'
    world.write_text(REST_WORLD.format(physics=PHYSICS, includes='\n'.join(includes)))
    t_sim, rest = 0, {}
    proc = server(world, env, tmp / 'rest.log')
    try:
        t0 = time.time()
        while t_sim < SETTLE_S and time.time() - t0 < 300:
            with contextlib.suppress(subprocess.TimeoutExpired):
                t_sim, rest = poses(run(['gz', 'topic', '-e', '-t', '/world/drone_rest/dynamic_pose/info', '-n', '1'],
                                        env, timeout=30).stdout)
    finally:
        stop(proc)
    for name, z_ref in REST.items():
        got = rest.get(f'{name}_rest')
        if got is None:
            results.append((f'{name}: rest', False, 'no pose from the server'))
            continue
        z, roll, pitch = got
        ok = abs(z - z_ref) < TOL_MM and abs(pitch) < TOL_DEG and abs(roll) < TOL_DEG
        results.append((f'{name}: rest at {t_sim} s sim', ok,
                        f'origin {z:.1f} mm (Isaac {z_ref}), roll {roll:.2f}, pitch {pitch:.2f} deg (Isaac level)'))


def marker_frame():
    """aruco_0_frame pose in the body frame (rotation, translation) from the model SDF."""
    s = (MODELS_DIR / MARKER_MODEL / 'model.sdf').read_text()
    m = re.search(rf'<frame name="{MARKER_FRAME}" attached_to="body">\s*<pose relative_to="body">([^<]+)</pose>', s)
    v = [float(x) for x in m.group(1).split()]
    return rpy_matrix(*v[3:]), np.array(v[:3])


def check_marker(tmp, env, results):
    R_bm, p_bm = marker_frame()
    p_m = np.array([0.0, 0.0, DRONE_Z]) + p_bm               # drone at (0, 0, DRONE_Z), level, yaw 0
    bare_model(MODELS_DIR / MARKER_MODEL, tmp, 'marker_drone', static=True)
    cams, truth = [], []
    for i, (a_deg, az_deg, d) in enumerate(VIEWS):
        a, az = math.radians(a_deg), math.radians(az_deg)
        out = np.array([math.sin(a) * math.cos(az), math.sin(a) * math.sin(az), -math.cos(a)])   # marker -> camera
        x_s = -out                                                   # sensor x looks at the marker
        z_s = np.array([1.0, 0.0, 0.0]) - x_s * x_s[0]               # image top towards the drone front
        z_s /= np.linalg.norm(z_s)
        R_ws = np.column_stack([x_s, np.cross(z_s, x_s), z_s])
        p_c = p_m + d * out
        pose = ' '.join(f'{v:.9f}' for v in (*p_c, *matrix_rpy(R_ws)))
        path = tmp / f'cam{i}'
        path.mkdir()
        cams.append(CAMERA.format(i=i, pose=pose, hfov=CAM_HFOV, w=CAM_W, h=CAM_H, path=path))
        R_wo = R_ws @ R_SENSOR_OPTICAL
        truth.append((R_wo.T @ R_bm, R_wo.T @ (p_m - p_c)))           # marker in the optical frame (drone level)
    world = tmp / 'marker.sdf'
    world.write_text(MARKER_WORLD.format(physics=PHYSICS, drone='marker_drone', z=DRONE_Z, cameras='\n'.join(cams)))
    proc = server(world, env, tmp / 'marker.log', rendering=True)
    # gz-sim renders a camera only while its image topic has a subscriber (then <save> writes the frames)
    subs = [subprocess.Popen(['gz', 'topic', '-e', '-t', f'check/cam{i}'], env=env, stdout=subprocess.DEVNULL,
                             stderr=subprocess.DEVNULL, start_new_session=True) for i in range(len(VIEWS))]
    try:
        t0 = time.time()
        while time.time() - t0 < 180:
            if all(len(list((tmp / f'cam{i}').glob('*.png'))) >= 3 for i in range(len(VIEWS))):
                break
            time.sleep(1.0)
    finally:
        for sp in subs:
            stop(sp)
        stop(proc)

    fx = (CAM_W / 2) / math.tan(CAM_HFOV / 2)
    K = np.array([[fx, 0, CAM_W / 2 - 0.5], [0, fx, CAM_H / 2 - 0.5], [0, 0, 1]])  # gz image centre, OpenCV pixels
    hx, hy = CORNERS_XY[0] / 2, CORNERS_XY[1] / 2
    obj = np.array([[-hx, hy, 0], [hx, hy, 0], [hx, -hy, 0], [-hx, -hy, 0]], dtype=np.float64)  # OpenCV corner order
    dic = cv2.aruco.Dictionary_get(cv2.aruco.DICT_4X4_50)
    prm = cv2.aruco.DetectorParameters_create()
    prm.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
    prm.perspectiveRemoveIgnoredMarginPerCell = 0.25     # drone_grasp_rl: helps with the bend
    for i, ((a_deg, az_deg, d), (R_t, p_t)) in enumerate(zip(VIEWS, truth)):
        name = f'aruco view {a_deg:2d} deg from below, azimuth {az_deg:3d}, {d:.2f} m'
        imgs = sorted((tmp / f'cam{i}').glob('*.png'), key=lambda f: int(f.stem.rsplit('_', 1)[1]))
        if not imgs:
            results.append((name, False, 'no image (rendering?)'))
            continue
        img = cv2.imread(str(imgs[-1]))
        corners, ids, _ = cv2.aruco.detectMarkers(cv2.cvtColor(img, cv2.COLOR_BGR2GRAY), dic, parameters=prm)
        found = [] if ids is None else ids.flatten().tolist()
        if found != [MARKER_ID]:
            results.append((name, False, f'ids found {found} (want [{MARKER_ID}])'))
            continue
        c = corners[0].reshape(4, 2).astype(np.float64)
        proj = (K @ (R_t @ obj.T + p_t[:, None])).T
        err = np.linalg.norm(proj[:, :2] / proj[:, 2:] - c, axis=1)
        _, rvec, tvec = cv2.solvePnP(obj, c, K, None, flags=cv2.SOLVEPNP_IPPE)
        R_e = cv2.Rodrigues(rvec)[0]
        dp = np.linalg.norm(tvec.flatten() - p_t)
        dr = math.degrees(math.acos(max(-1.0, min(1.0, (np.trace(R_t.T @ R_e) - 1) / 2))))
        side = cv2.arcLength(c.astype(np.float32), True) / 4
        ok = err.mean() < PX_MEAN_TOL and err.max() < PX_MAX_TOL
        results.append((name, None if (a_deg, az_deg, d) in INFO_VIEWS else ok,
                        f'id {MARKER_ID}, side {side:.0f} px, corners off by {err.mean():.2f} px mean / '
                        f'{err.max():.2f} max; PnP {dp * 1000:.1f} mm, {dr:.1f} deg'))


def main():
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    ap.add_argument('--keep', action='store_true', help='keep the temporary folder (worlds, logs, camera images)')
    a = ap.parse_args()
    if shutil.which('gz') is None:
        sys.exit('gz not on PATH: source the Gazebo / ROS 2 environment first')
    tmp = Path(tempfile.mkdtemp(prefix='drone_model_check_'))
    env = dict(os.environ, GZ_PARTITION=f'drone_model_check_{os.getpid()}', GZ_SIM_RESOURCE_PATH=str(tmp))
    results = []
    try:
        for name in REST:
            r = run(['gz', 'sdf', '-k', str(MODELS_DIR / name / 'model.sdf')], env)
            results.append((f'{name}: gz sdf -k', 'Valid' in r.stdout, (r.stdout + r.stderr).strip()[-200:]))
        check_rest(tmp, env, results)
        check_marker(tmp, env, results)
    finally:
        if a.keep:
            print(f'kept: {tmp}')
        else:
            shutil.rmtree(tmp, ignore_errors=True)
    for name, ok, msg in results:
        print(f"[{'INFO' if ok is None else 'PASS' if ok else 'FAIL'}] {name}: {msg}")
    judged = [ok for _, ok, _ in results if ok is not None]
    print(f'{sum(judged)}/{len(judged)} passed')
    sys.exit(0 if all(judged) else 1)


if __name__ == '__main__':
    main()
