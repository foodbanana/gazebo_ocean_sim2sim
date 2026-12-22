#!/usr/bin/env python3
"""tag_follow_node: the drone follows the boat by the AprilTag on the deck, with its own camera (sim only,
docs/tag_follow.md). What a companion computer on the drone would run: no link to the boat.

  camera image (/drone/camera/image_raw, 30 Hz) -> AprilTag detection (pupil-apriltags, tag36h11 id 0, 0.20 m)
    -> tag pose in the camera -> plate pose in the world with the PX4 pose estimate at the frame time
       (/drone/px4/estimate, interpolated) and the camera mount (config camera)
    -> boat filter (tagfilter.TagFilter: position, heading, velocity, yaw rate)
    -> follow target (follow.Follower) -> /drone/px4/setpoint (JSON, the PX4 bridge flies it in reference mode follow)

  in   /drone/camera/image_raw, /drone/camera/camera_info, /drone/px4/estimate (geometry_msgs/PoseStamped),
       /drone/follow/cmd (std_msgs/String JSON from the scene: {"mode": off|observe|hold|sweep, "offset_tag": [dx, dy],
       "yaw_offset": rad, "z": m, "p_start": [x, y, z], "yaw_start": rad, "sweep": {...}})
  out  /drone/px4/setpoint (std_msgs/String JSON {"t", "p", "v", "yaw", "state", "slewing"}) after every frame and at
       follow.rate Hz sim without frames; /drone/follow/status (std_msgs/String JSON, one per camera frame: detection,
       measured plate pose, filter state, follow state, timing)
  parameters: config (tag_follow.yaml), mode (initial mode, default off), use_sim_time (forced true)
  Needs pupil-apriltags in the Python venv (README).
"""
import bisect
import json
import math
import os
import sys
import time
from collections import deque

try:
    import pupil_apriltags
except ModuleNotFoundError:
    print('[tag_follow] pupil_apriltags not found: install it in the venv (~/vrx_ws/.venv/bin/python -m pip install '
          'pupil-apriltags==1.0.4.post11) and launch from a terminal with the venv active (README)', file=sys.stderr)
    sys.exit(1)

import cv2
import numpy as np
import rclpy
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import PoseStamped
from rclpy.executors import ExternalShutdownException, SingleThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import String

from ocean_sim2sim_follow import camera as camlib
from ocean_sim2sim_follow.follow import Follower


def stamp_s(stamp):
    return stamp.sec + stamp.nanosec * 1e-9


def r4(a):
    return None if a is None else [round(float(x), 4) for x in a]


class TagFollowNode(Node):
    def __init__(self):
        super().__init__('tag_follow')
        self.set_parameters([Parameter('use_sim_time', Parameter.Type.BOOL, True)])
        share = get_package_share_directory('ocean_sim2sim_follow')
        self.declare_parameter('config', os.path.join(share, 'config', 'tag_follow.yaml'))
        self.declare_parameter('mode', 'off')
        path = os.path.expanduser(self.get_parameter('config').value)
        self.cfg = cfg = camlib.load_config(path)
        self.cam, self.tag = cfg['camera'], cfg['tag']
        d = cfg['detector']
        self.det = pupil_apriltags.Detector(families=self.tag['family'], nthreads=int(d['nthreads']),
                                            quad_decimate=float(d['quad_decimate']), quad_sigma=float(d['quad_sigma']),
                                            refine_edges=int(bool(d['refine_edges'])),
                                            decode_sharpening=float(d['decode_sharpening']))
        self.K = camlib.intrinsics(self.cam)          # replaced by camera_info when it comes
        self.K_from = 'config'
        self.follower = Follower(cfg['follow'], cfg['filter'])
        self.follower.command({'mode': self.get_parameter('mode').value}, 0.0)
        self.est = deque(maxlen=600)                  # (t, p, R) PX4 estimate
        self.est_t = deque(maxlen=600)
        self.t_sp_pub = -1e9
        self.sp_period = 1.0 / float(cfg['follow']['rate'])
        self.n_frames = self.n_det = 0

        img_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, history=HistoryPolicy.KEEP_LAST)
        self.create_subscription(Image, self.cam['image_topic'], self._on_image, img_qos)
        self.create_subscription(CameraInfo, self.cam['info_topic'], self._on_info, 1)
        self.create_subscription(PoseStamped, '/drone/px4/estimate', self._on_estimate, 100)
        self.create_subscription(String, '/drone/follow/cmd', self._on_cmd, 10)
        self.pub_sp = self.create_publisher(String, '/drone/px4/setpoint', 10)
        self.pub_status = self.create_publisher(String, '/drone/follow/status', 50)
        self.create_timer(self.sp_period, self._on_timer)
        self.get_logger().info(f'config {path}: tag {self.tag["family"]} id {self.tag["id"]} size {self.tag["size"]} m, '
                               f'camera {self.cam["width"]}x{self.cam["height"]} hfov {self.cam["hfov_deg"]} deg, '
                               f'tilt {self.cam["tilt_from_down_deg"]} deg from down, yaw {self.cam["yaw_deg"]} deg; '
                               f'mode {self.follower.mode}')

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    # -- inputs --
    def _on_info(self, m):
        K = (m.k[0], m.k[4], m.k[2], m.k[5])
        if self.K_from != 'camera_info':
            cfgK = camlib.intrinsics(self.cam)
            if max(abs(a - b) for a, b in zip(K, cfgK)) > 0.5:
                self.get_logger().warn(f'camera_info intrinsics {K} differ from the config {cfgK}: using camera_info')
            self.K, self.K_from = K, 'camera_info'

    def _on_estimate(self, m):
        t = stamp_s(m.header.stamp)
        if self.est_t and t <= self.est_t[-1]:
            if t < self.est_t[-1] - 1.0:            # sim time went back (new sim): start over
                self.est.clear()
                self.est_t.clear()
            else:
                return
        o = m.pose.orientation
        self.est.append((t, np.array([m.pose.position.x, m.pose.position.y, m.pose.position.z]),
                         camlib.quat_to_R(o.x, o.y, o.z, o.w)))
        self.est_t.append(t)

    def _on_cmd(self, m):
        try:
            cmd = json.loads(m.data)
            self.follower.command(cmd, self.now())
            self.get_logger().info(f'command {cmd}')
        except (ValueError, KeyError, TypeError) as e:
            self.get_logger().error(f'/drone/follow/cmd rejected: {e}: {m.data[:200]}')

    def pose_at(self, t):
        """PX4 estimate at time t: (p, R, gap [s] to the nearest sample) or None (no estimate within 0.1 s)."""
        if not self.est:
            return None
        i = bisect.bisect_left(self.est_t, t)
        if i == 0 or i == len(self.est):
            j = 0 if i == 0 else len(self.est) - 1
            gap = abs(self.est_t[j] - t)
            return None if gap > 0.1 else (self.est[j][1], self.est[j][2], gap)
        (t0, p0, R0), (t1, p1, R1) = self.est[i - 1], self.est[i]
        a = (t - t0) / (t1 - t0) if t1 > t0 else 0.0
        gap = min(t - t0, t1 - t)
        if t1 - t0 > 0.2:
            return None
        return p0 + a * (p1 - p0), (R0 if a < 0.5 else R1), gap

    # -- camera frame --
    def _on_image(self, m):
        w0 = time.monotonic()
        t = stamp_s(m.header.stamp)
        self.n_frames += 1
        if m.encoding not in ('rgb8', 'bgr8', 'mono8'):
            self.get_logger().error(f'image encoding {m.encoding} not handled', throttle_duration_sec=10.0)
            return
        ch = 1 if m.encoding == 'mono8' else 3
        img = np.frombuffer(m.data, np.uint8).reshape(m.height, m.step)[:, :m.width * ch]
        gray = img if ch == 1 else cv2.cvtColor(img.reshape(m.height, m.width, 3),
                                                cv2.COLOR_RGB2GRAY if m.encoding == 'rgb8' else cv2.COLOR_BGR2GRAY)
        dets = self.det.detect(gray, estimate_tag_pose=True, camera_params=self.K, tag_size=float(self.tag['size']))
        st = {'t': round(t, 4), 'det': False, 'n_raw': len(dets)}
        best = None
        for d in dets:
            if d.tag_id != int(self.tag['id']) or d.hamming > int(self.tag['max_hamming']):
                continue
            if d.decision_margin < float(self.tag['min_margin']):
                st['rejected_margin'] = round(float(d.decision_margin), 1)
                continue
            best = d
        if best is not None:
            pose = self.pose_at(t)
            side = float(np.mean(np.linalg.norm(np.roll(best.corners, 1, axis=0) - best.corners, axis=1)))
            st.update(margin=round(float(best.decision_margin), 1), side_px=round(side, 1),
                      dist=round(float(np.linalg.norm(best.pose_t)), 4), pose_err=float(best.pose_err),
                      center_px=[round(float(v), 1) for v in best.center])
            if pose is None:
                st['no_estimate'] = True
            else:
                p_body, R_body, gap = pose
                p_tag, R_tag = camlib.tag_in_world(p_body, R_body, best.pose_R, best.pose_t, self.cam)
                yaw = camlib.yaw_of(R_tag)
                st.update(det=True, tag=r4([*p_tag, yaw]), est_gap=round(gap, 4),
                          tilt_deg=round(math.degrees(math.acos(max(-1.0, min(1.0, R_tag[2, 2])))), 2))
                st['filter'] = self.follower.on_detection(t, p_tag, yaw)
                self.n_det += 1
        sp = self._publish_setpoint()
        f = self.follower
        st.update(mode=f.mode, state=f.state, t_start=f.t_start, kf=r4(f.kf.x) if f.kf.ready else None, kf_t=f.kf.t,
                  sp=None if sp is None else {k: (r4(v) if isinstance(v, list) else v) for k, v in sp.items()},
                  proc_ms=round((time.monotonic() - w0) * 1000, 2), now=round(self.now(), 4))
        self.pub_status.publish(String(data=json.dumps(st)))

    def _publish_setpoint(self):
        t = self.now()
        sp = self.follower.setpoint(t)
        if sp is not None:
            self.pub_sp.publish(String(data=json.dumps(sp)))
            self.t_sp_pub = t
        return sp

    def _on_timer(self):
        t = self.now()
        if t < self.t_sp_pub:                       # sim time went back (new sim)
            self.t_sp_pub = -1e9
        if t - self.t_sp_pub >= self.sp_period * 0.99:
            self._publish_setpoint()


def main():
    rclpy.init()
    node = TagFollowNode()
    ex = SingleThreadedExecutor()
    ex.add_node(node)
    try:
        ex.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
