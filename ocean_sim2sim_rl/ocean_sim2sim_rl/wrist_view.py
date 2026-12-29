"""Policy view: the wrist color image with what the ArUco drone input sees (rl_policy_node -> /rl/wrist_view).

Drawn on a scaled copy of the image (RGB): the marker outline (green: pose found, red: corners only) and its axes, the
grasp point computed from the marker (yellow), the TCP (cyan) and text lines (policy state, drone input, detection).
For watching only: nothing here goes into the policy."""
import cv2
import numpy as np

GREEN, RED, YELLOW, CYAN, WHITE = (60, 230, 60), (255, 70, 70), (255, 220, 0), (0, 220, 255), (255, 255, 255)
FONT = cv2.FONT_HERSHEY_SIMPLEX


def _project(K, dist, p_cam):
    """Pixel of a point in the camera optical frame, None behind the camera."""
    p = np.asarray(p_cam, dtype=np.float64).reshape(1, 3)
    if p[0, 2] <= 1e-3:
        return None
    uv, _ = cv2.projectPoints(p, np.zeros(3), np.zeros(3), K, dist)
    uv = uv.reshape(2)
    return uv if np.all(np.isfinite(uv)) else None


def render(rgb, K, dist, width=640, corners=None, T_cam_marker=None, grasp_cam=None, tcp_cam=None, lines=()):
    """``rgb`` (H, W, 3) uint8; ``K`` (3, 3) and ``dist`` of the full image; ``corners`` (4, 2) px of the marker;
    ``T_cam_marker`` 4x4; ``grasp_cam``, ``tcp_cam`` points in the camera optical frame; ``lines`` [(text, rgb)].
    Returns the drawn image, ``width`` px wide (no upscaling)."""
    h0, w0 = rgb.shape[:2]
    s = width / w0 if width and width < w0 else 1.0
    img = cv2.resize(rgb, (round(w0 * s), round(h0 * s)), interpolation=cv2.INTER_AREA) if s != 1.0 else rgb.copy()
    Ks = np.array(K, dtype=np.float64)
    Ks[:2] *= s
    d = np.zeros(5) if dist is None else np.asarray(dist, dtype=np.float64)
    if corners is not None:
        c = np.round(np.asarray(corners) * s).astype(np.int32).reshape(-1, 1, 2)
        cv2.polylines(img, [c], True, GREEN if T_cam_marker is not None else RED, 2, cv2.LINE_AA)
    if T_cam_marker is not None:
        rvec = cv2.Rodrigues(np.asarray(T_cam_marker[:3, :3], dtype=np.float64))[0]
        cv2.drawFrameAxes(img, Ks, d, rvec, np.asarray(T_cam_marker[:3, 3], dtype=np.float64), 0.02, 2)
    for p, col, label in ((tcp_cam, CYAN, 'TCP'), (grasp_cam, YELLOW, 'grasp point (marker)')):
        uv = None if p is None else _project(Ks, d, p)
        if uv is None:
            continue
        u, v = int(round(uv[0])), int(round(uv[1]))
        cv2.drawMarker(img, (u, v), col, cv2.MARKER_CROSS, 18, 2, cv2.LINE_AA)
        cv2.putText(img, label, (u + 9, v - 9), FONT, 0.45, col, 1, cv2.LINE_AA)
    y = 6
    for text, col in lines:
        (tw, th), base = cv2.getTextSize(text, FONT, 0.5, 1)
        cv2.rectangle(img, (4, y), (14 + tw, y + th + base + 6), (0, 0, 0), -1)
        cv2.putText(img, text, (9, y + th + 3), FONT, 0.5, col, 1, cv2.LINE_AA)
        y += th + base + 8
    return img
