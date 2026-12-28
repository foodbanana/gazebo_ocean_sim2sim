"""ArUco drone input: the drone estimate's e^B, e^T and yaw from the wrist color image, as on the real robot.

No ground truth: the marker pose in the camera comes from the image (OpenCV ArUco detector + ``solvePnP``), the camera
and the TCP in the arm base frame from the joint angles at the image's capture time (forward kinematics of the
URDF). Then, as Isaac's ``drone_estimate`` defines them (``episode.drone_truth``):

- drone body in the arm base frame = camera optical frame x marker in the camera x (marker in the body)^-1
- e^B = grasp point (body + ``grasp_offset``) - TCP, in the arm base frame
- e^T = e^B in the TCP frame
- yaw = drone yaw relative to the arm base (Isaac Lab ``euler_xyz_from_quat`` z)

Marker (drone_grasp_rl ``assets/drone_markers.py``, [`docs/spry_plus.md`]): ``DICT_4X4_50`` id 0, a 40 mm printed
square (30 mm black) bent over the round underside, so the four black corners form a 29.67 (marker x, chord across
the body y) x 30.00 mm (marker y, along the body x) rectangle in one plane. The marker frame (``aruco_0_frame`` in the
drone SDF, OpenCV convention: x = image right, y = image up, z out of the face) sits at their center. ``solvePnP``
gets that rectangle with ``SOLVEPNP_IPPE``.
"""
import math

import cv2
import numpy as np
import torch

from . import rot
from .control import kinematics

MARKER_DEFAULTS = {
    'dictionary': 'DICT_4X4_50',
    'id': 0,
    'corner_w': 0.02967,    # [m] marker x: chord of the black edge across the body y
    'corner_h': 0.030,      # [m] marker y: black edge along the body x
}


def _detector(dictionary):
    d = cv2.aruco.getPredefinedDictionary(getattr(cv2.aruco, dictionary))
    if hasattr(cv2.aruco, 'ArucoDetector'):                 # OpenCV >= 4.7
        det = cv2.aruco.ArucoDetector(d, cv2.aruco.DetectorParameters())
        return det.detectMarkers
    params = cv2.aruco.DetectorParameters_create()          # OpenCV 4.6 (Ubuntu 24.04)
    return lambda gray: cv2.aruco.detectMarkers(gray, d, parameters=params)


class ArucoDrone:
    """Marker detection and the drone measurement from one image.

    ``urdf``: robot description text; ``joints``: arm joint names; ``K`` (3, 3), ``dist``: color intrinsics (the
    image's camera_info); ``marker_in_body``: (position (3,), rotation (3, 3)) of the marker frame in the drone body
    (``drone_positions.marker_from_sdf``); ``grasp_offset``: grasp point in the body (Isaac ``grasp_success``)."""

    def __init__(self, urdf, joints, K, dist, marker_in_body, grasp_offset, marker=None, base_link='link0',
                 tcp_link='rh_p12_rn_tcp', camera_link='wrist_camera_color_optical_frame'):
        self.m = dict(MARKER_DEFAULTS, **(marker or {}))
        self.K = np.asarray(K, dtype=np.float64).reshape(3, 3)
        self.dist = None if dist is None or not np.any(dist) else np.asarray(dist, dtype=np.float64)
        p, R = marker_in_body
        self.T_body_marker = np.eye(4)
        self.T_body_marker[:3, :3], self.T_body_marker[:3, 3] = R, p
        self.T_marker_body = np.linalg.inv(self.T_body_marker)
        self.grasp_offset = np.asarray(grasp_offset, dtype=np.float64)
        w, h = self.m['corner_w'] / 2, self.m['corner_h'] / 2
        # OpenCV corner order: top-left, top-right, bottom-right, bottom-left of the marker (y up)
        self.obj = np.array([[-w, h, 0.0], [w, h, 0.0], [w, -h, 0.0], [-w, -h, 0.0]])
        self.detect_fn = _detector(self.m['dictionary'])
        self.cam = kinematics(urdf, base_link, camera_link, joints)
        self.tcp = kinematics(urdf, base_link, tcp_link, joints)

    def detect(self, rgb):
        """Corners (4, 2) [px] of the drone's marker in an RGB image, None if not found."""
        gray = cv2.cvtColor(rgb, cv2.COLOR_RGB2GRAY)
        corners, ids, _ = self.detect_fn(gray)
        if ids is None:
            return None
        for c, i in zip(corners, ids.ravel()):
            if int(i) == self.m['id']:
                return c.reshape(4, 2).astype(np.float64)
        return None

    def marker_in_camera(self, corners):
        """4x4 pose of the marker frame in the camera optical frame, reprojection error [px]; None if solvePnP fails."""
        ok, rvec, tvec = cv2.solvePnP(self.obj, corners, self.K, self.dist, flags=cv2.SOLVEPNP_IPPE)
        if not ok:
            return None, None
        proj, _ = cv2.projectPoints(self.obj, rvec, tvec, self.K, self.dist)
        err = float(np.sqrt(np.mean(np.sum((proj.reshape(4, 2) - corners) ** 2, axis=1))))
        T = np.eye(4)
        T[:3, :3], T[:3, 3] = cv2.Rodrigues(rvec)[0], tvec.ravel()
        return T, err

    @staticmethod
    def _pose(kin, q):
        p, R = kin.fk(torch.as_tensor(q, dtype=torch.float32).reshape(1, -1))
        T = np.eye(4)
        T[:3, :3], T[:3, 3] = R[0].double().numpy(), p[0].double().numpy()
        return T

    def measure(self, corners, q):
        """Drone measurement from the marker corners and the arm joints at the capture time: dict with e_b, e_t (3,),
        yaw [rad], body (4x4 drone body in the arm base), reproj_px; None if the pose fails."""
        T_cam_marker, err = self.marker_in_camera(corners)
        if T_cam_marker is None:
            return None
        T_base_cam = self._pose(self.cam, q)
        T_base_tcp = self._pose(self.tcp, q)
        T_base_body = T_base_cam @ T_cam_marker @ self.T_marker_body
        grasp = T_base_body[:3, 3] + T_base_body[:3, :3] @ self.grasp_offset
        e_b = grasp - T_base_tcp[:3, 3]
        e_t = T_base_tcp[:3, :3].T @ e_b
        qd = rot.quat_from_matrix(torch.as_tensor(T_base_body[:3, :3])[None]).float()
        yaw = float(rot.euler_xyz_from_quat(qd)[2][0])
        return {'e_b': e_b.tolist(), 'e_t': e_t.tolist(), 'yaw': yaw, 'body': T_base_body, 'reproj_px': err,
                'depth': float(T_cam_marker[2, 3])}


def corner_rectangle_check(corners):
    """Shortest projected black edge [px] (a detection-limit diagnostic)."""
    c = np.asarray(corners)
    return float(min(np.linalg.norm(c[i] - c[(i + 1) % 4]) for i in range(4)))


def wrap_pi(a):
    return math.atan2(math.sin(a), math.cos(a))
