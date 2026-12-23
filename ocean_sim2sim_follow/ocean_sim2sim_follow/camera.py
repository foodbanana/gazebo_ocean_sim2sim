"""Drone camera of the tag follow (config/tag_follow.yaml camera) and the frame chain camera -> drone -> world.

Frames
  body     : drone body link, FLU (Gazebo / PX4 estimate in ENU, ocean_sim2sim_drone commander.estimate_R)
  sensor   : Gazebo camera sensor frame, x = optical axis, y left, z up. Pose in body = xyz, Rz(yaw) Ry(pitch) with
             pitch = 90 deg - tilt_from_down (positive pitch turns x down)
  optical  : image frame, z = optical axis, x right, y down (detector / camera_info convention)
  tag      : pupil-apriltags pose frame of the tag (pose_R, pose_t), z into the tag. Measured (scripts/check_follow.py
             F2, the real texture warped into a camera image): x = towards the image LEFT of the texture, y = towards
             its top (not the "x right, y down" of the AprilTag docs: 180 deg about z from that)
  plate    : the deck plate frame of apriltag.xacro (apriltag_frame): x = image top of the texture (bow), y = image left
             (port), z up out of the plate. tag x = plate +y, tag y = plate +x, tag z = plate -z.
"""
import math

import numpy as np
import yaml

# optical axes expressed in the sensor frame (columns): x_opt = -y_s, y_opt = -z_s, z_opt = x_s
R_SENSOR_OPTICAL = np.array([[0.0, 0.0, 1.0], [-1.0, 0.0, 0.0], [0.0, -1.0, 0.0]])
# detector tag axes expressed in the plate frame (columns): x_tag = +y_p, y_tag = +x_p, z_tag = -z_p
R_PLATE_TAG = np.array([[0.0, 1.0, 0.0], [1.0, 0.0, 0.0], [0.0, 0.0, -1.0]])


def load_config(path):
    with open(path, encoding='utf-8') as f:
        cfg = yaml.safe_load(f)
    for k in ('camera', 'tag', 'detector', 'filter', 'follow'):
        if k not in cfg:
            raise KeyError(f'{path}: section "{k}" missing')
    return cfg


def rot_y(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, 0.0, s], [0.0, 1.0, 0.0], [-s, 0.0, c]])


def rot_z(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])


def sensor_rpy(cam):
    """(roll, pitch, yaw) [rad] of the Gazebo sensor in the drone link."""
    return 0.0, math.radians(90.0 - float(cam['tilt_from_down_deg'])), math.radians(float(cam['yaw_deg']))


def T_body_optical(cam):
    """(R, t): optical frame in the drone body frame."""
    _, pitch, yaw = sensor_rpy(cam)
    return rot_z(yaw) @ rot_y(pitch) @ R_SENSOR_OPTICAL, np.asarray(cam['xyz'], dtype=float)


def intrinsics(cam):
    """(fx, fy, cx, cy) of the pinhole the SDF sets (explicit lens intrinsics)."""
    w, h = int(cam['width']), int(cam['height'])
    f = (w / 2.0) / math.tan(math.radians(float(cam['hfov_deg'])) / 2.0)
    return f, f, w / 2.0, h / 2.0


def sensor_sdf(cam, name='tag_camera'):
    """<sensor> element for the drone link (pose relative to the link)."""
    x, y, z = (float(v) for v in cam['xyz'])
    r, p, yw = sensor_rpy(cam)
    fx, fy, cx, cy = intrinsics(cam)
    noise = float(cam.get('noise_std', 0.0))
    noise_xml = (f'<noise><type>gaussian</type><mean>0</mean><stddev>{noise}</stddev></noise>' if noise > 0 else '')
    return f'''
      <!-- tag follow camera (ocean_sim2sim_follow config/tag_follow.yaml, added by the bringup launch) -->
      <sensor name="{name}" type="camera">
        <pose>{x} {y} {z} {r} {p} {yw}</pose>
        <always_on>true</always_on>
        <update_rate>{float(cam['rate'])}</update_rate>
        <visualize>false</visualize>
        <topic>{cam['image_topic']}</topic>
        <gz_frame_id>{cam['frame_id']}</gz_frame_id>
        <camera name="{name}">
          <camera_info_topic>{cam['info_topic']}</camera_info_topic>
          <horizontal_fov>{math.radians(float(cam['hfov_deg']))}</horizontal_fov>
          <image><width>{int(cam['width'])}</width><height>{int(cam['height'])}</height><format>R8G8B8</format></image>
          <clip><near>{float(cam['near'])}</near><far>{float(cam['far'])}</far></clip>
          <lens>
            <type>gnomonical</type>
            <scale_to_hfov>false</scale_to_hfov>
            <intrinsics><fx>{fx}</fx><fy>{fy}</fy><cx>{cx}</cx><cy>{cy}</cy><s>0</s></intrinsics>
          </lens>
          {noise_xml}
        </camera>
      </sensor>
'''


def rpy_of(R):
    """(roll, pitch, yaw) of R = Rz(yaw) Ry(pitch) Rx(roll) (SDF / URDF convention)."""
    return (math.atan2(R[2, 1], R[2, 2]), math.atan2(-R[2, 0], math.hypot(R[2, 1], R[2, 2])),
            math.atan2(R[1, 0], R[0, 0]))


# camera body look (visual only): small box behind the lens, lens cylinder ending at the optical centre
CAMERA_BOX = (0.030, 0.030, 0.024)      # [m] along the optical axis, sideways, up (sensor frame)
LENS = (0.0085, 0.008)                  # [m] radius, length


def visual_sdf(cam, name='tag_camera'):
    """<visual> elements that show the camera on the drone link (no collision, no inertial: the drone mass and
    contacts stay as they are). All geometry is behind the optical centre, so the camera does not see it."""
    _, pitch, yaw = sensor_rpy(cam)
    R_s = rot_z(yaw) @ rot_y(pitch)
    t_s = np.asarray(cam['xyz'], dtype=float)
    parts = [('body', np.array([-(LENS[1] + CAMERA_BOX[0] / 2), 0.0, 0.0]), np.eye(3),
              f'<box><size>{CAMERA_BOX[0]} {CAMERA_BOX[1]} {CAMERA_BOX[2]}</size></box>', '0.15 0.15 0.17 1'),
             ('lens', np.array([-LENS[1] / 2, 0.0, 0.0]), rot_y(math.pi / 2),   # cylinder axis z -> optical axis x
              f'<cylinder><radius>{LENS[0]}</radius><length>{LENS[1]}</length></cylinder>', '0.02 0.02 0.03 1')]
    out = ['      <!-- tag follow camera body (visual only, config/tag_follow.yaml camera.visual) -->']
    for part, p_local, R_local, geom, rgba in parts:
        p = t_s + R_s @ p_local
        r, pi, yw = rpy_of(R_s @ R_local)
        out += [f'      <visual name="{name}_{part}">',
                f'        <pose>{p[0]:.6f} {p[1]:.6f} {p[2]:.6f} {r:.6f} {pi:.6f} {yw:.6f}</pose>',
                f'        <geometry>{geom}</geometry>',
                f'        <material><ambient>{rgba}</ambient><diffuse>{rgba}</diffuse>'
                '<specular>0.3 0.3 0.3 1</specular></material>',
                '        <cast_shadows>false</cast_shadows>',
                '      </visual>']
    return '\n' + '\n'.join(out) + '\n'


def add_to_model(model_sdf, cam, name='tag_camera'):
    """Drone model SDF text with the camera sensor (and its visual body unless camera.visual is false) inside link
    cam['link'] (before its </link>)."""
    link = cam.get('link', 'body')
    start = model_sdf.find(f'<link name="{link}">')
    if start < 0:
        raise RuntimeError(f'drone model has no <link name="{link}">')
    end = model_sdf.find('</link>', start)
    if end < 0:
        raise RuntimeError(f'drone model link {link}: no </link>')
    vis = visual_sdf(cam, name) if cam.get('visual', True) else ''
    return model_sdf[:end] + sensor_sdf(cam, name) + vis + '    ' + model_sdf[end:]


def tag_in_world(p_body, R_body, R_opt_tag, t_opt_tag, cam):
    """Plate pose in the world from a detection (tag pose in the optical frame) and the drone pose (world).
    Returns (p_plate_world, R_world_plate)."""
    R_bo, t_bo = T_body_optical(cam)
    R_w_opt = R_body @ R_bo
    p = p_body + R_body @ t_bo + R_w_opt @ np.asarray(t_opt_tag, dtype=float).reshape(3)
    return p, R_w_opt @ np.asarray(R_opt_tag, dtype=float) @ R_PLATE_TAG.T


def yaw_of(R):
    """Heading of a frame's x axis in the world x-y plane [rad]."""
    return math.atan2(R[1, 0], R[0, 0])


def quat_to_R(x, y, z, w):
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi
