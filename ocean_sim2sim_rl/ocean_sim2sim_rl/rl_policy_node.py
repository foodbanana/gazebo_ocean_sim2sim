"""ROS 2 node: a drone_grasp_rl v2 policy grasps the drone in the Gazebo ocean scene (docs/rl_policy.md).

Needs the scene launched with the true state and the 120 Hz command stream:

  ros2 launch ocean_sim2sim_bringup wamv_arm.launch.py drone_motion:=static ground_truth:=true arm_command:=stream
  ros2 run ocean_sim2sim_rl rl_policy_node --ros-args -p checkpoint:=<run>/model_<n>.pt -p base_level:=L2

Clock: the 120 Hz physics ticks of the policy loop are the /joint_state_broadcaster/joint_states messages (240 Hz,
every Gazebo physics step) whose stamp is a multiple of 1/120 s; each tick waits for the boat and drone ground truth
of the same stamp. On a tick (Isaac ManagerBasedRLEnv.step order, ocean_sim2sim_rl.agent):

  every 4th tick: judge + terminations on the state now -> actor input -> actor -> TCP target, IK, gripper latch
  every tick:     joint ramp + stabilization -> /joint_command = q_cmd + lead_time * qd_cmd

lead_time: the Gazebo joints follow a position command with a first-order lag (gz_ros2_control position interface,
proportional gain 0.15 per 240 Hz step: 27.8 ms), where Isaac's drives get the position and the velocity target; the
lead gives the same tracking at constant velocity.

Drone input: drone_source model (Isaac measurement model on the true state) or aruco (the wrist color image: ArUco
marker -> solvePnP -> drone pose, with the joints at the image's capture time; ocean_sim2sim_rl.aruco). A detection
reaches the policy step after it was processed (sim time). With the model source the ArUco estimate runs alongside
(aruco_shadow) and is logged, so both can be compared on the same trajectory.

Image student checkpoints (drone_grasp_rl DistillationRunner: StudentModel, FrameAttentionModel = candidate 9 or
CnnGruModel = candidate 7-R): the scene needs student_camera:=true (128 x 96 RGB-D, /cam/wrist/student/image +
depth_image). Each policy step takes the frame of its tick (the newest with a stamp up to the tick, waiting up to
image_wait [s wall] for one no older than image_tolerance [s]), and the student's predictor (StudentModel runs) gets
the last 8 s of the base before the episode (ocean_sim2sim_rl.student_inputs). image_aug:=train puts drone_grasp_rl's
training augmentation on the student image (color, pixel noise, blur, depth noise, holes, occluding rectangles; no
background replacement), drawn per episode seed; off by default.

Topics in:  /robot_description, /joint_state_broadcaster/joint_states, /sim/boat_ground_truth,
            /sim/drone_ground_truth, /sim/robot_contacts (drone contact forces), /protective_stop,
            /cam/wrist/color/image_raw + camera_info (ArUco), /cam/wrist/student/image + depth_image (image
            student), /base/imu (base levels L2_imu / L2_deploy:
            ocean_sim2sim_rl.base_imu), /drone/px4/state (hover target for drone_pushed)
Topics out: /joint_command, /gripper/command, /rl/status (JSON per policy step), /rl/episode (JSON per episode),
            /rl/wrist_view (policy view), /rl/student_view (image student: its RGB-D input, while subscribed)
Services:   /rl/start (std_srvs/Trigger): start an episode at the next tick (after /sim/reset of the scene);
            /rl/stop: end it. The drone is switched off by /sim/drone_kill when the judge confirms the grasp.

Free run (free_run: rc = while the transmitter flies the drone, on, off; key f): for watching, not Isaac. The episode
does not end on the judge, the terminations or the time out: each is printed when it starts (the result keeps them
and Isaac's own end) and the policy goes on until x, /rl/stop or the scene's reset. After a failed close (drone motors
still on) the gripper opens again, the judge starts over and the policy may close again once the fingers are open.
The protective stop and a missing student frame still end it.
"""
import json
import math
import os
import queue
import time
from collections import deque
from pathlib import Path

import numpy as np
import rclpy
import torch
from nav_msgs.msg import Odometry
from rclpy.executors import ExternalShutdownException, SingleThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool, Float64, String
from std_srvs.srv import Trigger

from ament_index_python.packages import get_package_share_directory
from ocean_sim2sim_interface.drone_positions import marker_from_sdf
from ocean_sim2sim_interface.keys import KeyReader
from ocean_sim2sim_interface.kinematics import Chain
from sensor_msgs.msg import CameraInfo, Image, Imu

from . import measure, push_reference, rot, student_inputs, wrist_view
from .aruco import ArucoDrone, corner_rectangle_check
from .base_imu import ImuBaseEstimator, fixed_transform
from .agent import BASE_LEVELS, DRONE_SOURCES, JUDGES, Agent, default_joint_pos
from .control import kinematics
from .episode import CLOSING, FAILED, PHASE_NAMES, RobotBodies, State
from .offline_scenario import scripted_action
from .policy import Checkpoint

NS = 1_000_000_000
FREE_RUN = ('rc', 'on', 'off')
REOPEN_ANGLE = 0.05           # [rad] free run: the policy may close the gripper again once it is this far open


def stamp_ns(stamp):
    return stamp.sec * NS + stamp.nanosec


def odom_world(m):
    """nav_msgs/Odometry with the twist in the body frame (GroundTruthPublisher) -> world pose and velocities (np)."""
    p, q = m.pose.pose.position, m.pose.pose.orientation
    pos = np.array([p.x, p.y, p.z])
    quat = np.array([q.x, q.y, q.z, q.w])
    R = quat_matrix(quat)
    v, w = m.twist.twist.linear, m.twist.twist.angular
    return pos, quat, R @ np.array([v.x, v.y, v.z]), R @ np.array([w.x, w.y, w.z])


def quat_matrix(q):
    x, y, z, w = q
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def matrix_quat(R):
    return rot.quat_from_matrix(torch.tensor(R, dtype=torch.float64)).numpy()


def t32(a):
    return torch.tensor(np.asarray(a, dtype=np.float64)[None], dtype=torch.float32)


class RestFrame:
    """The level rest frame of the arm base for one episode (Isaac: the platform's rest pose): mean position and mean
    heading of the arm base over the last ``average`` s before the episode (the boat moves on the waves around it)."""

    def __init__(self, hist, now_ns, average):
        rows = [r for r in hist if r[0] >= now_ns - int(average * NS)]
        if not rows:
            raise RuntimeError('no arm base pose history for the rest frame')
        p = np.mean([r[1] for r in rows], axis=0)
        yaw = math.atan2(np.mean([math.sin(r[2]) for r in rows]), np.mean([math.cos(r[2]) for r in rows]))
        self.pos, self.yaw = p, yaw
        self.quat = np.array([0.0, 0.0, math.sin(yaw / 2), math.cos(yaw / 2)])
        self.R = quat_matrix(self.quat)
        self.samples = len(rows)

    def relative(self, pos, quat):
        """Pose in the rest frame: translation (1, 3), quaternion (1, 4) torch."""
        t = self.R.T @ (np.asarray(pos) - self.pos)
        q = rot.quat_mul(rot.quat_conjugate(t32(self.quat)), t32(quat))
        return t32(t), q


class RlPolicyNode(Node):
    def __init__(self):
        super().__init__('ocean_sim2sim_rl', parameter_overrides=[Parameter('use_sim_time', value=True)])
        p = self.declare_parameter
        ck_path = str(p('checkpoint', '').value)
        self.base_level = str(p('base_level', 'L2').value)
        self.drone_source = str(p('drone_source', 'model').value)
        self.seed = int(p('seed', 0).value)
        # base_level, drone_source and episode_seed may be changed between episodes (ros2 param set): read at /rl/start.
        # episode_seed -1 = seed + 1000 x episode number; >= 0 = this seed (same draws for several conditions)
        p('episode_seed', -1)
        self.episode_seed = -1
        self.lead_time = float(p('lead_time', 0.0278).value)
        self.rest_average = float(p('rest_average', 5.0).value)
        self.boat_link = str(p('boat_link', 'wamv/base_link').value)
        self.kill_drone = bool(p('kill_drone', True).value)
        self.gt_wait = float(p('ground_truth_wait', 0.5).value)       # [s wall] wait for a tick's ground truth
        self.log_dir = str(p('log_dir', '').value)
        self.gripper_raw_max = float(p('gripper_raw_max', 1150.0).value)
        self.gripper_upper = float(p('gripper_upper', 1.13514578304).value)
        self.gripper_joint = str(p('gripper_joint', 'rh_r1_joint').value)
        # plumbing checks instead of the actor: zero (arm still, gripper open) or scripted (steer the TCP onto the true
        # grasp point and close there, ocean_sim2sim_rl.offline_scenario.scripted_action)
        self.test_action = str(p('test_action', '').value)
        # ArUco drone input (drone_source aruco; with model: logged alongside when aruco_shadow)
        self.aruco_shadow = bool(p('aruco_shadow', True).value)
        self.image_topic = str(p('image_topic', '/cam/wrist/color/image_raw').value)
        self.camera_info_topic = str(p('camera_info_topic', '/cam/wrist/color/camera_info').value)
        # policy view for watching (/rl/wrist_view, wrist_view.py; GUI panel "Policy view"): drawn and published only
        # while something subscribes, at most wrist_view_rate [Hz wall] (0 = off)
        self.view_rate = float(p('wrist_view_rate', 15.0).value)
        self.view_width = int(p('wrist_view_width', 640).value)
        self.view_t = 0.0
        # image student (checkpoint of a student model run): wrist RGB-D frames of the student camera
        self.st_image_topic = str(p('student_image_topic', '/cam/wrist/student/image').value)
        self.st_depth_topic = str(p('student_depth_topic', '/cam/wrist/student/depth_image').value)
        self.image_wait = float(p('image_wait', 0.5).value)            # [s wall] wait for the frame of a policy step
        self.image_tol = float(p('image_tolerance', 0.009).value)      # [s] frame older than this: wait / late
        # optional student image augmentation (student_inputs.ImageAug: drone_grasp_rl's training augmentation without
        # the background replacement): off (default; Isaac evaluates on the clean render) / train; image_aug_p =
        # share of the episodes augmented. Read at /rl/start (may be changed between episodes); draws per episode seed
        p('image_aug', 'off')
        p('image_aug_p', 1.0)
        self.img_aug = None
        self.st_view_t = 0.0
        self.drone_model = str(p('drone_model', 'spry_plus_aruco').value)
        # boat IMU estimate (base levels L2_imu / L2_deploy; runs all the time, logged with every level)
        self.imu_topic = str(p('imu_topic', '/base/imu').value)
        self.imu_link = str(p('imu_link', 'wamv/imu_wamv_link').value)
        self.imu_kp = float(p('imu_kp', 0.5).value)
        self.imu_ki = float(p('imu_ki', 0.0625).value)
        self.imu_est = None
        self.imu_buf = deque(maxlen=2000)
        # drone_pushed reference: 'contact' = PX4 setpoint + the drone's tracking error at the first contact (the push
        # = displacement while touched; PX4 lags 4-10 cm behind a moving setpoint and sits off it in wind, Isaac's
        # hover controller stays within 16 mm mean / 42 mm p99), 'target' = the PX4 setpoint itself (Isaac literal)
        self.push_reference = str(p('push_reference', 'model').value)
        if self.push_reference not in push_reference.MODES:
            raise ValueError(f'push_reference must be one of {push_reference.MODES}: {self.push_reference}')
        # free run (module docstring): rc / on / off, read at /rl/start (may be changed between episodes; key f)
        self.free_run = str(p('free_run', 'rc').value)
        # grasp judge: train = the run's (env.yaml), eval = drone_grasp_rl's evaluation judge without the stall
        # condition (agent.Agent.set_judge); read at /rl/start
        p('judge', 'train')
        self.keys = bool(p('keys', True).value)         # keys in this terminal (s start, x stop, b / m inputs, i, h)
        self.start_tol = math.radians(float(p('start_pose_tolerance_deg', 3.0).value))
        self.last_result = None
        if self.test_action not in ('', 'zero', 'scripted'):
            raise RuntimeError(f'test_action must be empty, zero or scripted: {self.test_action}')
        if not ck_path:
            raise RuntimeError('parameter checkpoint (path of <run>/model_<n>.pt) is required')
        why = self._check_inputs(self.base_level, self.drone_source)
        if why:
            raise RuntimeError(why)
        self.ck = Checkpoint(ck_path)
        self.get_logger().info(self.ck.summary())
        self.is_student = self.ck.kind == 'student'
        self.st_rgb, self.st_depth = {}, {}                  # stamp -> frame, until both parts arrived
        self.st_frames = deque(maxlen=120)                   # (stamp ns, rgb (H, W, 3) uint8, depth (H, W) float32)
        self.arm_cfg = self.ck.action_cfg('arm_action')
        self.joints = list(self.arm_cfg['joint_names'])
        self.tick_ns = int(round(self.ck.physics_dt * NS))
        self.decimation = int(round(self.ck.step_dt / self.ck.physics_dt))

        self.agent = None
        self.urdf = None
        self.aruco = None
        self.cam_info = None
        self.joint_buf = deque(maxlen=480)        # (ns, q) of every joint state (images are stamped at any step)
        self.dets = deque(maxlen=64)              # ArUco detections: capture t, available t, e_b, e_t, yaw
        self.latest_js_ns = 0
        self.px4_target = deque(maxlen=300)      # (sim t, PX4 position setpoint in the world) of this flight
        self.px4_manual = False                  # the transmitter flies the drone (PX4 Position mode)
        self.rc_sticks_off = False               # ... with a stick off centre (PX4 has no position setpoint then)
        tb = [float(v) for v in p('train_box', [0.45, -0.20, 0.70, 0.65, 0.20, 0.80]).value]
        self.train_box = (np.array(tb[:3]), np.array(tb[3:]))   # grasp point box of the training resets (arm base)
        self.boat_gt = deque(maxlen=480)
        self.drone_gt = deque(maxlen=480)
        self.contacts = deque(maxlen=480)
        self.pending = deque()
        self.base_hist = deque(maxlen=int(60.0 / self.ck.physics_dt))   # (ns, link0 pos, yaw, quat) per tick
        self.imu_hist = deque(maxlen=int(60.0 / self.ck.physics_dt))    # (ns, heave, yaw, roll, pitch) per tick
        self.protective_stop = False
        self.start_req = False
        self.stop_req = False
        self.episode = None
        self.episodes_done = 0
        self.stats = {'ticks': 0, 'gt_late': 0, 'gt_missing': 0}
        self.kill_cli = self.create_client(Trigger, '/sim/drone_kill')

        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(String, '/robot_description', self._on_description, latched)
        self.create_subscription(JointState, '/joint_state_broadcaster/joint_states', self._on_joints, 100)
        self.create_subscription(Odometry, '/sim/boat_ground_truth', lambda m: self._on_gt(self.boat_gt, m), 100)
        self.create_subscription(Odometry, '/sim/drone_ground_truth', lambda m: self._on_gt(self.drone_gt, m), 100)
        self.create_subscription(String, '/sim/robot_contacts', self._on_contacts, 100)
        self.create_subscription(Bool, '/protective_stop', self._on_pstop, 10)
        self.create_subscription(CameraInfo, self.camera_info_topic, self._on_camera_info, 10)
        self.create_subscription(String, '/drone/px4/state', self._on_px4_state, 10)
        self.create_subscription(Image, self.image_topic, self._on_image, 5)
        self.create_subscription(Imu, self.imu_topic, self._on_imu, 200)
        self.st_view_pub = None
        if self.is_student:
            self.create_subscription(Image, self.st_image_topic, lambda m: self._on_student(m, self.st_rgb), 20)
            self.create_subscription(Image, self.st_depth_topic, lambda m: self._on_student(m, self.st_depth), 20)
            self.st_view_pub = self.create_publisher(Image, '/rl/student_view', 2) if self.view_rate > 0 else None
        self.cmd_pub = self.create_publisher(JointState, '/joint_command', 100)
        self.grip_pub = self.create_publisher(Float64, '/gripper/command', 10)
        self.status_pub = self.create_publisher(String, '/rl/status', 100)
        self.episode_pub = self.create_publisher(String, '/rl/episode', latched)
        self.view_pub = self.create_publisher(Image, '/rl/wrist_view', 2) if self.view_rate > 0 else None
        self.create_service(Trigger, '/rl/start', self._on_start)
        self.create_service(Trigger, '/rl/stop', self._on_stop)
        self.key_q = queue.SimpleQueue()
        self.key_reader = KeyReader(self.key_q.put) if self.keys else None
        if self.key_reader is not None and self.key_reader.start():
            self.create_timer(0.05, self._on_keys)       # keys handled in the executor thread
            self._say(KEY_HELP)
        self.get_logger().info(f'base input {self.base_level}, drone input {self.drone_source}, seed {self.seed}, '
                               f'lead {self.lead_time * 1000:.1f} ms'
                               + (f', TEST ACTIONS {self.test_action} (not the actor)' if self.test_action else '')
                               + '; waiting for /robot_description')

    @staticmethod
    def _check_inputs(level, source):
        if level not in BASE_LEVELS:
            return f'base_level must be one of {BASE_LEVELS}: {level}'
        if source not in DRONE_SOURCES:
            return f'drone_source must be one of {DRONE_SOURCES}: {source}'
        return None

    def _agent(self, level, source):
        return Agent(self.ck, self.urdf, level, source, self.seed, shadow_aruco=self.aruco_shadow)

    # -- inputs ------------------------------------------------------------------------------------------------
    def _on_camera_info(self, msg):
        if self.aruco is not None or self.urdf is None:
            return
        self.cam_info = msg
        sdf = Path(get_package_share_directory('ocean_sim2sim_gazebo')) / 'models' / self.drone_model / 'model.sdf'
        marker = marker_from_sdf(sdf.read_text())
        if marker is None:
            self.get_logger().warn(f'{sdf}: no aruco_0_frame, no ArUco drone input')
            self.aruco = False
            return
        grasp_offset = self.ck.termination_params('grasp_success')['grasp_offset']
        self.aruco = ArucoDrone(self.urdf, self.joints, np.array(msg.k).reshape(3, 3), np.array(msg.d), marker,
                                grasp_offset, base_link=self.arm_cfg['base_link'], tcp_link=self.arm_cfg['tip_link'])
        self.cam_link = kinematics(self.urdf, self.arm_cfg['base_link'], 'wrist_camera', self.joints)
        self.grasp_offset = np.asarray(grasp_offset, dtype=np.float64)
        self.get_logger().info(f'ArUco drone input: {self.drone_model} marker {np.round(marker[0], 4).tolist()} in '
                               f'the body, K fx {msg.k[0]:.2f} cx {msg.k[2]:.2f} cy {msg.k[5]:.2f}, '
                               f'{msg.width}x{msg.height}')

    def _on_px4_state(self, msg):
        try:
            d = json.loads(msg.data)
        except ValueError:
            return
        manual = bool((d.get('rc') or {}).get('manual'))
        sticks = (d.get('rc') or {}).get('sticks')
        self.rc_sticks_off = bool(manual and sticks and max(abs(x) for x in sticks) > 0.02)
        if manual != self.px4_manual:
            self.px4_target.clear()              # the setpoint source changes (scene target <-> PX4's own)
        self.px4_manual = manual
        if d.get('t') is None or not d.get('armed'):
            return
        t = float(d['t'])
        target = self._manual_setpoint(t, d) if manual else d.get('target')
        if target is None:
            return
        if self.px4_target and not 0.0 < t - self.px4_target[-1][0] < 1.0:
            self.px4_target.clear()              # a new flight (reset) or a sim restart
        self.px4_target.append((t, np.asarray(target, dtype=np.float64)))

    def _manual_setpoint(self, t, d):
        """Transmitter flight (PX4 Position mode): PX4's own setpoint (px4_setpoint.point of /drone/px4/state: per axis
        its position; with the stick of that axis pushed PX4 gives a speed only, carried on from the previous point at
        every 50 Hz message by the commander)."""
        return (d.get('px4_setpoint') or {}).get('point')

    def _new_pref(self, t):
        """drone_pushed reference of an episode from time t (None without PX4 setpoints). Transmitter flight: the
        'contact' reference on PX4's own setpoint (the response model is the one of an Offboard setpoint)."""
        if not self.px4_target:
            return None
        return push_reference.PushReference('contact' if self.px4_manual else self.push_reference, self._setpoint_at,
                                            t, t_first=self.px4_target[0][0])

    def _drone_reference(self, ep, s):
        """Reference of the drone (world) for drone_pushed (Isaac: the hover controller's reference_pos_w): see
        push_reference.py (push_reference model / contact / target; transmitter flight: contact on PX4's own
        setpoint); the drone's start position without PX4 (drone_mode fixed). All three go to ep['ref_now'] (log,
        largest offsets while they count)."""
        contact = s.drone_contact_N > self.push_threshold
        if ep['killed'] and ep.get('ref_now'):
            # motors off: the PX4 state of the flight is over, keep the last reference
            return ep['ref_now'][ep['pref'].mode] if ep['pref'] is not None else ep['drone_ref']
        if ep['manual'] != self.px4_manual or (ep['pref'] is None and self.px4_target):
            ep['manual'] = self.px4_manual       # hand-over / take-back during the episode, or setpoints arrived
            ep['pref'] = self._new_pref(s.time)
        if ep['pref'] is None:
            if self.px4_manual:                  # no PX4 setpoint yet: the drone at its last step without contact
                ep['ref_source'] = 'transmitter_drone'
                if not ep['rc_touched'] and not contact:
                    ep['drone_ref'] = s.drone_pos.clone()
                ep['rc_touched'] = ep['rc_touched'] or contact
            else:
                ep['ref_source'] = 'start'
            ep['ref_now'] = {k: ep['drone_ref'] for k in push_reference.MODES}
            return ep['drone_ref']
        refs = ep['pref'].update(s.time, s.drone_pos[0].double().numpy(), contact)
        if refs is None:
            ep['ref_now'] = {k: ep['drone_ref'] for k in push_reference.MODES}
            return ep['drone_ref']
        ep['ref_source'] = 'px4_transmitter' if ep['manual'] else 'px4'
        ep['ref_now'] = {k: t32(v) for k, v in refs.items()}
        return t32(ep['pref'].ref)

    @property
    def push_threshold(self):
        """Contact force [N] of the run's drone_pushed term (0.5 N without the term)."""
        t = self.agent.term.terms.get('drone_pushed_closing') if self.agent is not None else None
        return float(t['threshold']) if t else 0.5

    def _push_counts(self, ag, s):
        """True when this step's drone offset counts for drone_pushed (closing, contact, the term's stage)."""
        t = ag.term.terms.get('drone_pushed_closing')
        if t is None or ag.judge.phase != CLOSING or s.drone_contact_N <= t['threshold']:
            return False
        return t['stage'] == 'any' or (t['stage'] == 'closing') != bool(ag.judge.gripped)

    def _setpoint_at(self, t, extrapolate):
        """PX4 position setpoint (world, 10 Hz in /drone/px4/state, this flight only) at sim time t: interpolated,
        held before the first sample, after the last one extrapolated by at most 0.1 s (extrapolate) or None."""
        pts = self.px4_target
        if not pts:
            return None
        if t <= pts[0][0]:
            return pts[0][1]
        if t > pts[-1][0]:
            if not extrapolate:
                return None
            if len(pts) == 1:
                return pts[-1][1]
            (t0, x0), (t1, x1) = pts[-2], pts[-1]
            return x1 + (x1 - x0) * (min(t - t1, 0.1) / (t1 - t0)) if t1 > t0 else x1
        for i in range(len(pts) - 1, 0, -1):     # newest first (t is usually recent)
            (t0, x0), (t1, x1) = pts[i - 1], pts[i]
            if t0 <= t <= t1:
                return x0 + (x1 - x0) * ((t - t0) / (t1 - t0)) if t1 > t0 else x1
        return pts[-1][1]

    def _on_imu(self, msg):
        st = msg.header.stamp
        a, w = msg.linear_acceleration, msg.angular_velocity
        self.imu_buf.append((st.sec * NS + st.nanosec, (w.x, w.y, w.z), (a.x, a.y, a.z)))

    # -- image student frames ----------------------------------------------------------------------------------
    def _on_student(self, msg, store):
        """Student camera color / depth part; a frame is complete when both parts of a stamp arrived."""
        ns = stamp_ns(msg.header.stamp)
        if msg.encoding == '32FC1':
            a = np.frombuffer(msg.data, dtype=np.float32).reshape(msg.height, msg.step // 4)[:, :msg.width].copy()
        else:
            a = np.frombuffer(msg.data, dtype=np.uint8).reshape(msg.height, msg.step)[:, :msg.width * 3]
            a = a.reshape(msg.height, msg.width, 3)
            a = a[:, :, ::-1].copy() if msg.encoding == 'bgr8' else a.copy()
        store[ns] = a
        if ns in self.st_rgb and ns in self.st_depth:
            self.st_frames.append((ns, self.st_rgb.pop(ns), self.st_depth.pop(ns)))
            for d in (self.st_rgb, self.st_depth):         # parts that never got their pair
                for t in [t for t in d if t < ns]:
                    del d[t]
            self._process()

    def _frame_ready(self, ns):
        """A student frame no older than image_tolerance at tick ns is there."""
        return any(ns - int(self.image_tol * NS) <= t <= ns + self.tick_ns // 4 for t, _, _ in reversed(self.st_frames))

    def _needs_frame(self, ns):
        """Tick ns is a policy step of the image student (an episode start or a step in it)."""
        if not self.is_student:
            return False
        if self.episode is None:
            return self.start_req
        ep = self.episode
        return round((ns - ep['ns0']) / self.tick_ns) // self.decimation > ep['policy_steps']

    def _student_frame(self, ns):
        """(image (4, H, W), age [s]) of the newest frame with a stamp up to tick ns, or (None, None)."""
        for t, rgb, depth in reversed(self.st_frames):
            if t <= ns + self.tick_ns // 4:
                return student_inputs.rgbd_image(rgb, depth, aug=self.img_aug), (ns - t) / NS
        return None, None

    def _publish_student_view(self, header, img):
        """/rl/student_view: the student's input as it sees it, RGB | depth (0 = invalid, black), 4x up."""
        if (self.st_view_pub is None or self.st_view_pub.get_subscription_count() == 0
                or time.monotonic() - self.st_view_t < 1.0 / self.view_rate):
            return
        self.st_view_t = time.monotonic()
        x = img.numpy()
        rgb = (x[:3].transpose(1, 2, 0) * 255).astype(np.uint8)
        d = x[3]
        dv = np.where(d > 0, 255 - (d * 255).clip(0, 255), 0).astype(np.uint8)    # near = bright
        out = np.concatenate([rgb, np.repeat(dv[..., None], 3, -1)], axis=1).repeat(4, 0).repeat(4, 1)
        out = np.ascontiguousarray(out)
        self.st_view_pub.publish(Image(header=header, height=out.shape[0], width=out.shape[1], encoding='rgb8',
                                       is_bigendian=0, step=out.shape[1] * 3, data=out.tobytes()))

    def _feed_imu(self, ns):
        """IMU samples up to the tick into the estimator (it runs all the time, the filters stay settled)."""
        if self.imu_est is None:
            return
        while self.imu_buf and self.imu_buf[0][0] <= ns:
            t, w, a = self.imu_buf.popleft()
            self.imu_est.update(t / NS, w, a)

    def _imu_input(self):
        """IMU estimate for the actor (base levels L2_imu / L2_deploy), else None."""
        return self.imu_est.output() if self.base_level in measure.BaseMeasurement.IMU_LEVELS else None

    def _control_pose(self, base_in_rest):
        """Base pose in the rest frame for the stabilization: L2_deploy takes the tilt from the IMU estimate (the L2
        stabilization uses only roll / pitch of it; heave / yaw come from the base measurement)."""
        if self.base_level != 'L2_deploy':
            return base_in_rest
        o = self.imu_est.output()
        z = torch.zeros(1)
        q = rot.quat_from_euler_xyz(z + o['roll'], z + o['pitch'], z)
        return base_in_rest[0], q.float()

    def _joints_at(self, ns):
        for t, q in reversed(self.joint_buf):
            if abs(t - ns) <= self.tick_ns // 4:
                return q
            if t < ns:
                return None
        return None

    def _on_image(self, msg):
        if not self.aruco:
            return
        ns = stamp_ns(msg.header.stamp)
        q = self._joints_at(ns)
        if q is None:
            self.stats['image_no_joints'] = self.stats.get('image_no_joints', 0) + 1
            return
        w0 = time.perf_counter()
        img = np.frombuffer(msg.data, dtype=np.uint8).reshape(msg.height, msg.step)[:, :msg.width * 3]
        img = img.reshape(msg.height, msg.width, 3)
        if msg.encoding == 'bgr8':
            img = img[:, :, ::-1]
        corners = self.aruco.detect(img)
        m = self.aruco.measure(corners, q) if corners is not None else None
        avail = max(self.get_clock().now().nanoseconds, self.latest_js_ns)
        ms = (time.perf_counter() - w0) * 1000
        if m is not None:
            self.dets.append({'t': ns / NS, 'avail': avail / NS, 'e_b': m['e_b'], 'e_t': m['e_t'], 'yaw': m['yaw']})
        ep = self.episode
        if ep is not None:
            ep['images'].append(self._image_record(ns, q, corners, m, (avail - ns) / 1e6, ms))
        if (self.view_pub is not None and self.view_pub.get_subscription_count() > 0
                and time.monotonic() - self.view_t >= 1.0 / self.view_rate):
            self.view_t = time.monotonic()
            self._publish_view(msg.header, img, ns, q, corners, m)

    def _publish_view(self, header, img, ns, q, corners, m):
        """The policy view (wrist_view.render): marker, grasp point from the marker, TCP, state lines."""
        a = self.aruco
        T = a.marker_in_camera(corners)[0] if corners is not None else None
        T_cam_base = np.linalg.inv(a._pose(a.cam, q))
        tcp_cam = (T_cam_base @ np.append(a._pose(a.tcp, q)[:3, 3], 1.0))[:3]
        grasp_cam = (T @ a.T_marker_body @ np.append(a.grasp_offset, 1.0))[:3] if T is not None else None
        out = wrist_view.render(img, a.K, a.dist, self.view_width, corners, T, grasp_cam, tcp_cam,
                                self._view_lines(ns, corners, m))
        self.view_pub.publish(Image(header=header, height=out.shape[0], width=out.shape[1], encoding='rgb8',
                                    is_bigendian=0, step=out.shape[1] * 3, data=out.tobytes()))

    def _view_lines(self, ns, corners, m):
        V = wrist_view
        ep, lines = self.episode, []
        if ep is not None:
            t = float(ep['log'][-1]['t']) if ep['log'] else 0.0
            lines.append((f'policy RUNNING  episode {ep["index"]}  {PHASE_NAMES[self.agent.judge.phase]}  {t:.1f} s',
                          V.GREEN))
        else:
            r = self.last_result
            last = f'  (last: {",".join(r["reasons"])})' if r else ''
            lines.append((f'policy waiting: s in the policy terminal starts{last}', V.WHITE))
        lines.append(('drone input: ArUco from this camera' if self.drone_source == 'aruco'
                      else 'drone input: model (true state + noise), not this camera', V.CYAN))
        if m is not None:
            lines.append((f'marker DETECTED  depth {m["depth"]:.2f} m  grasp point {np.linalg.norm(m["e_b"]) * 100:.1f} cm',
                          V.GREEN))
        elif corners is not None:
            lines.append(('marker corners found, pose failed', V.YELLOW))
        else:
            age = f'  (last detection {ns / NS - self.dets[-1]["t"]:.2f} s ago)' if self.dets else ''
            lines.append((f'marker NOT detected{age}', V.RED))
        if ep is not None and ep['log']:
            lines.append((f'true distance to the grasp point {float(ep["log"][-1]["dist"]) * 100:.1f} cm (judge only)',
                          V.WHITE))
        return lines

    def _image_record(self, ns, q, corners, m, latency_ms, ms):
        """Per image of an episode: detection, ArUco measurement and the truth at the capture time, Isaac's view test."""
        rec = {'t': ns / NS, 'detected': m is not None, 'latency_ms': round(latency_ms, 2), 'proc_ms': round(ms, 2)}
        if corners is not None:
            rec['edge_px'] = round(corner_rectangle_check(corners), 1)
        if m is not None:
            rec.update(e_b=[round(v, 5) for v in m['e_b']], e_t=[round(v, 5) for v in m['e_t']],
                       yaw=round(m['yaw'], 5), reproj_px=round(m['reproj_px'], 3), depth=round(m['depth'], 4))
        boat, drone = self._find(self.boat_gt, ns), self._find(self.drone_gt, ns)
        if boat is None or drone is None:
            return rec
        bpos, bquat = self._base(boat)[:2]
        Rb = quat_matrix(bquat)
        dp, dq_ = odom_world(drone)[:2]
        Rd = Rb.T @ quat_matrix(dq_)
        body = Rb.T @ (np.asarray(dp) - bpos)
        tcp = self.aruco._pose(self.aruco.tcp, q)
        e_b = body + Rd @ self.grasp_offset - tcp[:3, 3]
        yaw = float(rot.euler_xyz_from_quat(rot.quat_from_matrix(torch.as_tensor(Rd)[None]).float())[2][0])
        cam = self.aruco._pose(self.cam_link, q)
        view = measure.marker_view(t32(cam[:3, 3]), t32(matrix_quat(cam[:3, :3])), t32(body), t32(matrix_quat(Rd)))
        seen = bool(measure.marker_seen(view, self.agent.drone.p)[0])
        rec.update(true_e_b=[round(float(v), 5) for v in e_b], true_yaw=round(yaw, 5), isaac_seen=seen,
                   true_depth=round(float(view[0][0]), 4), u=round(float(view[1][0]), 1), v=round(float(view[2][0]), 1),
                   cos=round(float(view[4][0]), 3))
        return rec

    def _on_description(self, msg):
        if self.agent is not None:
            return
        self.urdf = msg.data
        self.agent = self._agent(self.base_level, self.drone_source)
        self.bodies = RobotBodies(lambda u, b, t, j: kinematics(u, b, t, j), self.urdf, self.joints,
                                  self.arm_cfg['base_link'])
        T = Chain(self.urdf, self.boat_link, self.arm_cfg['base_link']).fk([])
        self.T_boat_base = T
        self.lower = self.agent.arm.kin.lower.numpy()
        try:
            R_bi, p_bi = fixed_transform(self.urdf, self.arm_cfg['base_link'], self.imu_link)
            hp = self.agent.base.p['imu_hp_hz']
            self.imu_est = ImuBaseEstimator(hp_hz=hp, kp=self.imu_kp, ki=self.imu_ki, R_bi=R_bi, r_b=-p_bi)
            self.get_logger().info(f'IMU {self.imu_link} at {np.round(p_bi, 4).tolist()} in '
                                   f'{self.arm_cfg["base_link"]}: base estimate from {self.imu_topic}')
        except (ValueError, KeyError) as e:
            self.get_logger().warn(f'no IMU base estimate ({self.imu_link}: {e}); L2_imu / L2_deploy unavailable')
        self.upper = self.agent.arm.kin.upper.numpy()
        self.get_logger().info(f'robot description: {self.boat_link} -> {self.arm_cfg["base_link"]} '
                               f'{np.round(T[:3, 3], 4).tolist()}; ready (/rl/start after /sim/reset)')

    def _on_gt(self, dq, m):
        dq.append((stamp_ns(m.header.stamp), m))
        self._process()

    def _on_contacts(self, msg):
        try:
            d = json.loads(msg.data)
        except ValueError:
            return
        f = sum(v.get('drone_N', 0.0) for v in d.get('links', {}).values())
        self.contacts.append((d['sec'] * NS + d['nanosec'], f))

    def _on_pstop(self, msg):
        self.protective_stop = bool(msg.data)

    def _on_joints(self, msg):
        if self.agent is None:
            return
        ns = stamp_ns(msg.header.stamp)
        self.latest_js_ns = max(self.latest_js_ns, ns)
        idx = {n: i for i, n in enumerate(msg.name)}
        self.joint_buf.append((ns, [msg.position[idx[n]] for n in self.joints]))
        k = round(ns / self.tick_ns)
        if abs(ns - k * self.tick_ns) > self.tick_ns // 4:
            return                    # a 240 Hz step between two 120 Hz ticks
        self.pending.append((ns, msg, time.monotonic()))
        self._process()

    @staticmethod
    def _find(dq, ns):
        for t, m in reversed(dq):
            if t == ns:
                return m
            if t < ns:
                return None
        return None

    def _process(self):
        while self.pending:
            ns, msg, t_wall = self.pending[0]
            boat, drone = self._find(self.boat_gt, ns), self._find(self.drone_gt, ns)
            if boat is None or drone is None:
                newest = min(self.boat_gt[-1][0] if self.boat_gt else 0, self.drone_gt[-1][0] if self.drone_gt else 0)
                if newest <= ns and time.monotonic() - t_wall < self.gt_wait:
                    return            # not arrived yet: wait
                # missed (or late): the newest older one
                boat = boat or next((m for t, m in reversed(self.boat_gt) if t <= ns), None)
                drone = drone or next((m for t, m in reversed(self.drone_gt) if t <= ns), None)
                self.stats['gt_late'] += 1
            if (self._needs_frame(ns) and not self._frame_ready(ns)
                    and time.monotonic() - t_wall < self.image_wait):
                return                # the student camera frame of this policy step is not there yet: wait
            self.pending.popleft()
            if boat is None or drone is None:
                self.stats['gt_missing'] += 1
                if self.episode is not None:
                    self._end(['no_ground_truth'])
                continue
            self._tick(ns, msg, boat, drone)

    # -- state -------------------------------------------------------------------------------------------------
    def _base(self, boat):
        """Arm base (link0) pose and velocities in the world from the boat ground truth (numpy)."""
        bp, bq, bv, bw = odom_world(boat)
        Rb = quat_matrix(bq)
        T = self.T_boat_base
        pos = bp + Rb @ T[:3, 3]
        R = Rb @ T[:3, :3]
        return pos, matrix_quat(R), bv + np.cross(bw, pos - bp), bw, math.atan2(R[1, 0], R[0, 0])

    def _state(self, ns, js, base, drone):
        """The full true state (policy steps only: forward kinematics of the gripper body and the camera)."""
        idx = {n: i for i, n in enumerate(js.name)}
        q = np.array([js.position[idx[n]] for n in self.joints])
        qd = np.array([js.velocity[idx[n]] if js.velocity else 0.0 for n in self.joints])
        g = js.position[idx[self.gripper_joint]]
        base_pos, base_quat, base_vel, bw, _ = base
        dp, dq_, dv, dw = odom_world(drone)
        q_t, qd_t = t32(q), t32(qd)
        bpos, bquat, bvel, bang = t32(base_pos), t32(base_quat), t32(base_vel), t32(bw)
        (gp, gq, gv, gw), (cp, cq, _, _) = self.bodies(q_t, qd_t, bpos, bquat, bvel, bang)
        f = 0.0
        for t, m in reversed(self.contacts):
            if t <= ns:
                f = m
                break
        return State(base_pos=bpos, base_quat=bquat, base_lin_vel=bvel, base_ang_vel=bang, q=q_t, qd=qd_t,
                     gripper_angle=float(g), gripper_pos=gp, gripper_quat=gq, gripper_lin_vel=gv, gripper_ang_vel=gw,
                     camera_pos=cp, camera_quat=cq, drone_pos=t32(dp), drone_quat=t32(dq_), drone_lin_vel=t32(dv),
                     drone_ang_vel=t32(dw), drone_contact_N=float(f), time=ns / NS)

    # -- policy loop -------------------------------------------------------------------------------------------
    def _tick(self, ns, js, boat, drone):
        """One 120 Hz tick. The episode clock is the stamp: tick k = (stamp - start) / (1/120 s). Ticks without a
        message (dropped, or the node fell behind) still advance the joint ramp with the newest base pose, without a
        command, so the ramp keeps Isaac's timing; a policy step falling on a missed tick runs at the next tick."""
        w0 = time.perf_counter()
        self.stats['ticks'] += 1
        base = self._base(boat)
        base_pos, base_quat = base[0], base[1]
        self.base_hist.append((ns, base_pos, base[4], base_quat))
        self._feed_imu(ns)
        if self.imu_est is not None and self.imu_est.t is not None:
            o = self.imu_est.output()
            self.imu_hist.append((ns, float(o['heave']), float(o['yaw']), float(o['roll']), float(o['pitch'])))
        if self.start_req and self.episode is None:
            self.start_req = False
            self._begin(ns, js, base, drone)
            self._timing(w0)
            return
        ep = self.episode
        if ep is None:
            return
        if self.stop_req:
            self.stop_req = False
            self._end(['stopped'])
            return
        if self.protective_stop:
            self._end(['protective_stop'])
            return
        ag = self.agent
        base_in_rest = self._control_pose(ep['rest'].relative(base_pos, base_quat))
        k = round((ns - ep['ns0']) / self.tick_ns)
        while ep['k_next'] < k:                      # missed ticks: ramp only
            ag.physics_tick(base_in_rest)
            ep['k_next'] += 1
            ep['missed'] += 1
        if k < ep['k_next']:
            return                                   # an old tick (out of order)
        if k // self.decimation > ep['policy_steps']:
            w1 = time.perf_counter()
            ep['policy_steps'] = k // self.decimation
            s = self._state(ns, js, base, drone)
            s.drone_reference = self._drone_reference(ep, s)
            done, reasons = ag.judge_step(s)
            if self._push_counts(ag, s):
                ep['sticks_moved_closing'] = ep['sticks_moved_closing'] or self.rc_sticks_off
                for k2, r in ep['ref_now'].items():
                    ep['push'][k2] = max(ep['push'][k2], float((s.drone_pos - r).norm()))
            if ag.kill_drone and self.kill_drone and not ep['killed']:
                ep['killed'] = True
                ep['t_kill'] = s.time
                if self.kill_cli.service_is_ready():
                    self.kill_cli.call_async(Trigger.Request())
            self._record(ep, s, after_judge=True)
            if reasons and ep['isaac_end'] is None:
                ep['isaac_end'] = (round(s.time - ep['t0'], 3), list(reasons))
            if ep['free']:
                done = self._free_step(ep, ag, s, reasons)
            if done:
                self._end(reasons)
                return
            img = self._image_input(ep, ns, js)
            if self.is_student and img is None:
                self._end(['no_image'])
                return
            ag.observe(s, base_in_rest, self._detections(ep, s.time), s.time, base_imu=self._imu_input(), image=img)
            self._act(ep, s)
            ep['policy_ms'].append((time.perf_counter() - w1) * 1000)
        q_cmd, qd_cmd = ag.physics_tick(base_in_rest)
        self._send(q_cmd, qd_cmd)
        ep['k_next'] = k + 1
        ep['ticks'] += 1
        self._timing(w0)

    def _free_step(self, ep, ag, s, reasons):
        """Free run, after the judge and the terminations of a policy step: prints each of Isaac's episode ends when it
        starts (time_out once, the others at most once a second) and goes on; after a failed close with the drone
        motors on, the gripper opens again (Agent.retry, _act). Returns False: the episode goes on."""
        t = round(s.time - ep['t0'], 2)
        for r in reasons:
            if r in ep['active'] or t - ep['noted'].get(r, -1e9) < 1.0 or (r == 'time_out' and r in ep['noted']):
                continue
            ep['noted'][r] = t
            ep['events'].append([t, r])
            if r == 'success':
                ep['successes'] += 1
                what = ('the drone is held' + (' with its motors off' if ep['killed'] else '')
                        + '; x stops the policy, r in the scene terminal brings the next drone')
            elif r.startswith('failed:'):
                ep['failed_closes'] += 1
                what = ('the drone motors are off: r in the scene terminal for the next drone' if ep['killed'] else
                        'the gripper opens again, the policy may close again once it is open')
            elif r == 'time_out':
                what = f'Isaac\'s episode length {ag.max_steps * self.ck.step_dt:.0f} s; the policy goes on'
            else:
                what = 'the policy goes on'
            self._note(f'[FREE] {t:.2f} s: {r} (Isaac ends the episode here) -> {what}')
        ep['active'] = set(reasons)
        if ag.judge.phase == FAILED and not ep['killed']:
            ag.retry(float(s.gripper_angle))
            ep['reopen'] = True
        return False

    def _image_input(self, ep, ns, js):
        """The image student's RGB-D input of the policy step at tick ns (None: not a student, or no frame)."""
        if not self.is_student:
            return None
        img, age = self._student_frame(ns)
        if img is None:
            return None
        ep['img_age'].append(age)
        ep['img_late'] += age > self.image_tol
        self._publish_student_view(js.header, img)
        return img

    def _predictor_past(self, ns, rest):
        """Image student with a predictor: (poses (L, 7), imu (L, 4) or None) of the predictor history at an episode
        start: one per policy step ending base_lag before tick ns, the true base pose in the rest frame and the IMU
        estimate (older than the record: its oldest sample)."""
        ag = self.agent
        n, stride = ag.predictor_length, self.decimation
        lag = round(ag.predictor_lag / self.ck.physics_dt)
        rows = list(self.base_hist)[::-1][lag::stride][:n][::-1]
        rows = [rows[0]] * (n - len(rows)) + rows
        poses = []
        for _, p, _, q in rows:
            t, qr = rest.relative(p, q)
            poses.append(torch.cat([t, qr], dim=-1)[0])
        imu = None
        if ag.base.imu_level and self.imu_hist:
            by_ns = {r[0]: r[1:] for r in self.imu_hist}
            first = self.imu_hist[0][1:]
            imu = torch.tensor([by_ns.get(r[0], first) for r in rows], dtype=torch.float32)
        return torch.stack(poses), imu

    def _detections(self, ep, now):
        """ArUco detections captured after the last policy step's newest one and available (processed) by now."""
        out = [d for d in self.dets if d['t'] > ep['det_t'] and d['avail'] <= now + 1e-9]
        if out:
            ep['det_t'] = max(d['t'] for d in out)
        ep['n_dets'] = len(out)
        return out

    def _timing(self, w0):
        dt = (time.perf_counter() - w0) * 1000
        ep = self.episode
        if ep is not None:
            ep['tick_ms'].append(dt)

    def _begin(self, ns, js, base, drone):
        ag = self.agent
        s = self._state(ns, js, base, drone)
        base_pos, base_quat = base[0], base[1]
        rest = RestFrame(self.base_hist, ns, self.rest_average)
        base_in_rest = self._control_pose(rest.relative(base_pos, base_quat))
        past = None
        if ag.base.l2_imu:
            n, stride = ag.base.history_length, self.decimation
            rows = list(self.base_hist)[::-1][::stride][:n][::-1]       # one per policy step, ending now
            if rows:
                vals = []
                for _, p, y, _q in rows:
                    t = rest.R.T @ (p - rest.pos)
                    vals.append((t[2], math.atan2(math.sin(y - rest.yaw), math.cos(y - rest.yaw))))
                past = torch.tensor(vals, dtype=torch.float32).T
        seed = self.episode_seed if self.episode_seed >= 0 else self.seed + 1000 * self.episodes_done
        if self.img_aug is not None:
            self.img_aug.reset(seed)
        pred_poses, pred_imu = self._predictor_past(ns, rest) if ag.predictor_length else (None, None)
        ag.reset(s.q, s.gripper_angle, base_in_rest, past, seed=seed, pred_poses=pred_poses, pred_imu=pred_imu)
        drone_b = rot.quat_apply_inverse(s.base_quat, s.drone_pos - s.base_pos)[0]
        self.episode = ep = {
            'index': self.episodes_done, 'seed': seed, 't0': s.time, 'ns0': ns, 'k_next': 0, 'policy_steps': 0,
            'missed': 0, 'tick_ms': [], 'ticks': 0, 'rest': rest, 'killed': False,
            't_kill': None, 'drone_ref': s.drone_pos.clone(), 'log': [], 'gripper_cmd': None,
            'pref': self._new_pref(s.time), 'manual': self.px4_manual, 'rc_touched': False,
            'sticks_moved_closing': False,
            'push': {k: 0.0 for k in push_reference.MODES},
            'drone_start_base': [round(float(v), 4) for v in drone_b],
            'grasp_start_base': [round(float(v), 4) for v in
                                 rot.quat_apply_inverse(s.base_quat, ag.judge.grasp_point_w(s) - s.base_pos)[0]],
            'history_s': round(len(past[0]) * self.ck.step_dt, 1) if past is not None else None,
            'max_track_err': 0.0, 'min_dist': math.inf, 'wall0': time.time(),
            'images': [], 'det_t': s.time, 'n_dets': 0, 'img_age': [], 'img_late': 0, 'policy_ms': [],
            'free': self.free_run == 'on' or (self.free_run == 'rc' and self.px4_manual), 'isaac_end': None,
            'events': [], 'active': set(), 'noted': {}, 'reopen': False, 'successes': 0, 'failed_closes': 0}
        s.drone_reference = self._drone_reference(ep, s)
        img = self._image_input(ep, ns, js)
        if self.is_student and img is None:
            self.episode = None
            self.get_logger().error('episode not started: no student camera frame (student_camera:=true?)')
            return
        ag.observe(s, base_in_rest, base_imu=self._imu_input(), image=img)
        self._act(ep, s)
        q_cmd, qd_cmd = ag.physics_tick(base_in_rest)
        self._send(q_cmd, qd_cmd)
        ep['k_next'], ep['ticks'] = 1, 1
        self.get_logger().info(
            f'episode {ep["index"]} start (seed {seed}): drone body in base {ep["drone_start_base"]}, rest frame from '
            f'{rest.samples} ticks, L2 history {ep["history_s"]} s')
        g = np.asarray(ep['grasp_start_base'])
        lo, hi = self.train_box
        out = [f'{"xyz"[i]} {g[i]:+.2f} ({lo[i]:+.2f} ~ {hi[i]:+.2f})' for i in range(3) if not lo[i] <= g[i] <= hi[i]]
        ep['in_train_box'] = not out
        if self.key_reader is not None and self.key_reader.old is not None:
            self._say(f'[START] episode {ep["index"]}: grasp point {np.round(g, 3).tolist()} in the arm base, '
                      + ('inside the training box' if not out else 'OUTSIDE the training box: ' + ', '.join(out))
                      + (', drone flown by the transmitter' if ep['manual'] else '')
                      + ('\n  free run: Isaac\'s episode ends are printed, the policy goes on until x (or r in the '
                         'scene terminal)' if ep['free'] else ''))

    def _act(self, ep, s):
        action = None
        if self.test_action == 'zero':
            action = torch.tensor([[0.0, 0.0, 0.0, 2.0]])
        elif self.test_action == 'scripted':
            action = scripted_action(vars(s))
        a, g = self.agent.act(s, action)
        if ep['reopen']:                             # free run after a failed close: open before the next close
            if float(s.gripper_angle) > REOPEN_ANGLE:
                self.agent.grip.reset()
                g = self.agent.grip.open_pos
            else:
                ep['reopen'] = False
        raw = min(self.gripper_raw_max, max(0.0, g / self.gripper_upper * self.gripper_raw_max))
        if ep['gripper_cmd'] != raw:
            ep['gripper_cmd'] = raw
            self.grip_pub.publish(Float64(data=raw))
        self._record(ep, s, after_judge=False)

    def _send(self, q_cmd, qd_cmd):
        q = (q_cmd + self.lead_time * qd_cmd)[0].numpy().astype(np.float64)
        q = np.minimum(np.maximum(q, self.lower + 1e-4), self.upper - 1e-4)
        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.name = self.joints
        msg.position = q.tolist()
        self.cmd_pub.publish(msg)

    def _record(self, ep, s, after_judge):
        ag = self.agent
        if after_judge:
            ep['min_dist'] = min(ep['min_dist'], ag.judge.dist)
            return
        err = float((s.q - ag.arm.q_cmd).abs().max())
        ep['max_track_err'] = max(ep['max_track_err'], err)
        st = ag.status()
        st.update(t=round(s.time - ep['t0'], 4), track_err_deg=round(math.degrees(err), 3),
                  phase_name=PHASE_NAMES[ag.judge.phase], contact_N=round(s.drone_contact_N, 3))
        self.status_pub.publish(String(data=json.dumps(st)))
        ep['log'].append({'t': s.time - ep['t0'], 'obs': ag.obs[0].tolist(), 'action': ag.last_action[0].tolist(),
                          'q': s.q[0].tolist(), 'q_cmd': ag.arm.q_cmd[0].tolist(), 'phase': ag.judge.phase,
                          'dist': ag.judge.dist, 'drone_pos': s.drone_pos[0].tolist(),
                          'base_pos': s.base_pos[0].tolist(), 'base_quat': s.base_quat[0].tolist(),
                          'drone_truth': ag.truth[0, :8].tolist(), 'seen_isaac': ag.marker_visible,
                          'n_dets': ep['n_dets'], 'contact_N': s.drone_contact_N,
                          'drone_refs': {k: v[0].tolist() for k, v in ep['ref_now'].items()},
                          'shadow': None if ag.shadow_out is None else ag.shadow_out[0].tolist(),
                          'student': None if ag.student is None else {
                              'img_age_ms': round(ep['img_age'][-1] * 1000, 2) if ep['img_age'] else None,
                              'future': None if ag.student.future is None else ag.student.future[0].tolist()},
                          'imu': None if self.imu_est is None else {k: (float(v) if np.isscalar(v) else
                                                                        [float(x) for x in v])
                                                                    for k, v in self.imu_est.output().items()
                                                                    if k not in ('ready', 't')}})

    def _end(self, reasons):
        ep, ag = self.episode, self.agent
        self.episode = None
        self.episodes_done += 1
        res = {'episode': ep['index'], 'seed': ep['seed'], 'checkpoint': f'{self.ck.run_name}/{self.ck.path.name}',
               'base_level': self.base_level, 'drone_source': self.drone_source, 'test_action': self.test_action,
               'reasons': reasons,
               'success': (ep['isaac_end'][1] if ep['isaac_end'] else reasons) == ['success'], 'steps': ag.step_count,
               'duration_s': round(ag.step_count * self.ck.step_dt, 3), 'judge': ag.judge.summary(),
               'judge_mode': ag.judge_mode,
               'drone_start_base': ep['drone_start_base'], 'min_dist': round(ep['min_dist'], 4),
               'grasp_start_base': ep['grasp_start_base'], 'in_train_box': ep['in_train_box'],
               'max_track_err_deg': round(math.degrees(ep['max_track_err']), 3), 'killed': ep['killed'],
               'ticks': ep['ticks'], 'missed_ticks': ep['missed'],
               'policy_step_ms': {'mean': round(float(np.mean(ep['policy_ms'])), 2) if ep['policy_ms'] else None,
                                  'p99': round(float(np.percentile(ep['policy_ms'], 99)), 2) if ep['policy_ms']
                                  else None},
               'tick_ms': {'mean': round(float(np.mean(ep['tick_ms'])), 2) if ep['tick_ms'] else None,
                           'p99': round(float(np.percentile(ep['tick_ms'], 99)), 2) if ep['tick_ms'] else None,
                           'max': round(float(np.max(ep['tick_ms'])), 2) if ep['tick_ms'] else None},
               'wall_s': round(time.time() - ep['wall0'], 2), 'stats': dict(self.stats),
               'aruco': self._aruco_summary(ep['images']), 'drone_reference': ep.get('ref_source'),
               'push_reference': ep['pref'].mode if ep['pref'] is not None else None,
               'push_offset_max': {k2: round(v, 4) for k2, v in ep['push'].items()},
               'touched': bool(ep['pref'] is not None and ep['pref'].touched),
               'sticks_moved_closing': ep['sticks_moved_closing'],
               'policy': self.ck.kind}
        if self.is_student:
            ages = np.asarray(ep['img_age']) * 1000
            res['image'] = {'frames': len(ages), 'late': ep['img_late'], 'tolerance_ms': self.image_tol * 1000,
                            'age_ms': None if not len(ages) else {'mean': round(float(ages.mean()), 2),
                                                                  'max': round(float(ages.max()), 2)},
                            'aug': self.img_aug.params() if self.img_aug is not None else None}
        if ep['free']:
            ie = ep['isaac_end']
            res['free_run'] = {'isaac_end': ie, 'successes': ep['successes'], 'failed_closes': ep['failed_closes'],
                               'events': ep['events'][:200]}
        self.episode_pub.publish(String(data=json.dumps(res)))
        self.last_result = res
        if self.key_reader is not None and self.key_reader.old is not None:
            j = res['judge']
            if ep['free']:
                head = (f'===== episode {ep["index"]} (free run): ended {reasons} after {res["duration_s"]} s, '
                        f'{ep["successes"]} success, {ep["failed_closes"]} failed closes; Isaac would have ended it '
                        + (f'at {ie[0]} s {ie[1]}' if ie else 'later') + ' (')
            else:
                head = (f'===== episode {ep["index"]}: {"SUCCESS" if res["success"] else "FAILED"} {reasons} after '
                        f'{res["duration_s"]} s (')
            self._say(f'{head}base {self.base_level}, drone {self.drone_source}); close '
                      f'{j.get("dist_close")} m from the grasp point =====  -> scene terminal: r to reset'
                      + ('\n  (a stick was off centre while the fingers closed: PX4 had no position setpoint, the '
                         'drone_pushed reference is rough then; hold the sticks still for the grasp)'
                         if ep['sticks_moved_closing'] else ''))
        self.get_logger().info(f'episode {ep["index"]} end: {reasons} after {res["duration_s"]} s, judge '
                               f'{res["judge"]["phase"]}, min dist {res["min_dist"]} m, max tracking error '
                               f'{res["max_track_err_deg"]} deg, missed ticks {ep["missed"]}, tick {res["tick_ms"]} ms')
        if self.log_dir:
            d = Path(os.path.expanduser(self.log_dir))
            d.mkdir(parents=True, exist_ok=True)
            with open(d / 'episodes.jsonl', 'a') as f:
                f.write(json.dumps(res) + '\n')
            rest = ep['rest']
            torch.save({'result': res, 'log': ep['log'], 'terms': self.agent.term_names, 'images': ep['images'],
                        'rest': {'pos': rest.pos.tolist(), 'yaw': rest.yaw}},   # base truth in the rest frame
                       d / f'episode_{ep["index"]:04d}_{self.base_level}_{self.drone_source}_seed{ep["seed"]}.pt')

    @staticmethod
    def _aruco_summary(images):
        """Images of the episode, detected, Isaac view test passed, position error of e^B at the capture time [mm]."""
        if not images:
            return None
        det = [r for r in images if r['detected']]
        err = [1000 * float(np.linalg.norm(np.subtract(r['e_b'], r['true_e_b']))) for r in det if 'true_e_b' in r]
        yaw = [abs(math.degrees(math.atan2(math.sin(2 * (r['yaw'] - r['true_yaw'])),
                                           math.cos(2 * (r['yaw'] - r['true_yaw']))) / 2))
               for r in det if 'true_yaw' in r]
        return {'images': len(images), 'detected': len(det),
                'isaac_seen': sum(bool(r.get('isaac_seen')) for r in images),
                'e_b_err_mm': None if not err else {'median': round(float(np.median(err)), 2),
                                                    'p90': round(float(np.percentile(err, 90)), 2),
                                                    'max': round(float(np.max(err)), 2)},
                'yaw_err_deg_median': None if not yaw else round(float(np.median(yaw)), 2),
                'latency_ms_median': round(float(np.median([r['latency_ms'] for r in images])), 1),
                'proc_ms_median': round(float(np.median([r['proc_ms'] for r in images])), 2)}

    # -- services ----------------------------------------------------------------------------------------------
    def _on_start(self, req, res):
        res.success, res.message = self._request_start()
        return res

    def _arm_at_start(self):
        """None if the measured arm joints are at the run's start pose (Isaac init_state = the scene's init_pose after
        /sim/reset), else why not."""
        if not self.joint_buf:
            return 'no joint states yet'
        q = np.asarray(self.joint_buf[-1][1])
        err = np.abs(q - np.asarray(default_joint_pos(self.ck, self.joints)))
        i = int(err.argmax())
        if err[i] > self.start_tol:
            return (f'the arm is not at the start pose ({self.joints[i]} {math.degrees(err[i]):.1f} deg off, '
                    f'tolerance {math.degrees(self.start_tol):.0f}): reset the scene first (/sim/reset, key r in the '
                    f'scene terminal)')
        return None

    def _request_start(self):
        """Start an episode at the next tick (/rl/start, key s). Returns (ok, message)."""
        why = None
        if self.agent is None:
            why = 'no /robot_description yet'
        elif self.episode is not None:
            why = 'an episode is running'
        elif not self.boat_gt or not self.drone_gt:
            why = 'no /sim/boat_ground_truth or /sim/drone_ground_truth (launch ground_truth:=true, a drone)'
        elif self.protective_stop:
            why = 'protective stop is on (/sim/reset clears it)'
        elif self.count_publishers('/joint_command') > 1:
            why = 'another node publishes /joint_command (a second policy or teleop node?)'
        elif not self.base_hist or (self.base_hist[-1][0] - self.base_hist[0][0]) / NS < self.rest_average:
            why = f'less than {self.rest_average} s of base poses for the rest frame'
        why = why or self._arm_at_start()
        level = str(self.get_parameter('base_level').value)
        source = str(self.get_parameter('drone_source').value)
        why = why or self._check_inputs(level, source)
        aug = str(self.get_parameter('image_aug').value)
        if not why and aug not in student_inputs.ImageAug.MODES:
            why = f'image_aug must be one of {student_inputs.ImageAug.MODES}: {aug}'
        free = str(self.get_parameter('free_run').value)
        if not why and free not in FREE_RUN:
            why = f'free_run must be one of {FREE_RUN}: {free}'
        judge = str(self.get_parameter('judge').value)
        if not why and judge not in JUDGES:
            why = f'judge must be one of {JUDGES}: {judge}'
        if not why and level in measure.BaseMeasurement.IMU_LEVELS:
            if self.imu_est is None or self.imu_est.t is None:
                why = f'base_level {level}: no IMU estimate (no {self.imu_topic} yet, or IMU link {self.imu_link})'
            elif not self.imu_est.ready:
                why = (f'base_level {level}: IMU estimate settling ({self.imu_est.t - self.imu_est.t0:.0f} of '
                       f'{self.imu_est.warmup:.0f} s)')
        if not why and self.is_student and not self.st_frames:
            why = (f'image student: no student camera frames on {self.st_image_topic} + {self.st_depth_topic} '
                   '(launch the scene with student_camera:=true)')
        if not why and source == 'aruco' and not self.aruco:
            why = f'drone_source aruco: no ArUco detector (no {self.camera_info_topic} yet, or no marker on the drone)'
        if why:
            return False, why
        if (level, source) != (self.base_level, self.drone_source):
            self.agent = self._agent(level, source)
            self.base_level, self.drone_source = level, source
            self.get_logger().info(f'inputs changed: base {level}, drone {source}')
        if judge != self.agent.judge_mode:
            self.get_logger().info(f'grasp judge: {self.agent.judge_mode} -> {judge}')
        self.agent.set_judge(judge)
        self.episode_seed = int(self.get_parameter('episode_seed').value)
        self.free_run = free
        p_aug = float(self.get_parameter('image_aug_p').value)
        if aug == 'off' or not self.is_student:
            self.img_aug = None
        elif self.img_aug is None or self.img_aug.p_aug != p_aug:
            self.img_aug = student_inputs.ImageAug(p_aug)
            self.get_logger().info(f'student image augmentation on (Isaac training augmentation without the '
                                   f'background, share of episodes {p_aug})')
        self.start_req = True
        return True, f'starting at the next tick (base {level}, drone {source})'

    def _on_stop(self, req, res):
        res.success = self.episode is not None
        self.stop_req = res.success
        res.message = 'stopping' if res.success else 'no episode running'
        return res

    # -- keys (this terminal) ----------------------------------------------------------------------------------
    @staticmethod
    def _say(text):
        print(f'\n{text}', flush=True)

    def _note(self, text):
        if self.key_reader is not None and self.key_reader.old is not None:
            self._say(text)
        else:
            self.get_logger().info(text)

    def _on_keys(self):
        while True:
            try:
                key = self.key_q.get_nowait()
            except queue.Empty:
                return
            if key == 's':
                ok, msg = self._request_start()
                self._say(f'[START] {msg}' if ok else f'[START] refused: {msg}')
            elif key == 'x':
                ok = self.episode is not None
                self.stop_req = ok
                self._say('[STOP] stopping the episode (the arm stays where it is)' if ok else '[STOP] no episode running')
            elif key == 'b':
                self._cycle('base_level', list(BASE_LEVELS))
            elif key == 'm':
                self._cycle('drone_source', list(DRONE_SOURCES))
            elif key == 'f':
                self._cycle('free_run', list(FREE_RUN))
            elif key == 'i':
                self._info()
            elif key in ('h', '?'):
                self._say(KEY_HELP)

    def _cycle(self, name, values):
        cur = str(self.get_parameter(name).value)
        new = values[(values.index(cur) + 1) % len(values)] if cur in values else values[0]
        self.set_parameters([Parameter(name, value=new)])
        self._say(f'[INPUT] {name}: {cur} -> {new} (from the next start)')

    def _info(self):
        r = self.last_result
        free = self.get_parameter('free_run').value
        free_now = ('' if free != 'rc' else ' = on (the transmitter flies the drone)' if self.px4_manual
                    else ' = off (no transmitter flight)')
        lines = ['[STATE]',
                 f'  checkpoint {self.ck.run_name}/{self.ck.path.name} ({self.ck.kind})',
                 *(['  student camera: ' + (f'{len(self.st_frames)} recent frames' if self.st_frames else
                                            'no frames (student_camera:=true?)'),
                    f'  image augmentation: {self.get_parameter("image_aug").value}'] if self.is_student else []),
                 f'  next start: base {self.get_parameter("base_level").value}, drone '
                 f'{self.get_parameter("drone_source").value}',
                 f'  free run (next start): {free}{free_now}',
                 f'  grasp judge (next start): {self.get_parameter("judge").value}',
                 '  episode: ' + ('running' + (' (free run)' if self.episode['free'] else '')
                                  if self.episode is not None else 'none'),
                 '  arm: ' + (self._arm_at_start() or 'at the start pose'),
                 '  IMU estimate: ' + ('none' if self.imu_est is None or self.imu_est.t is None else
                                       'ready' if self.imu_est.ready else
                                       f'settling ({self.imu_est.t - self.imu_est.t0:.0f} s)'),
                 '  ArUco detector: ' + ('ready' if self.aruco else 'none'),
                 '  drone: ' + ('flown by the transmitter (PX4 manual)' if self.px4_manual else
                                'PX4 setpoint (scene motion)' if self.px4_target else 'no PX4 setpoint'),
                 '  last episode: ' + ('none' if r is None else
                                       f'{r["episode"]} {r["reasons"]} after {r["duration_s"]} s (base {r["base_level"]}, '
                                       f'drone {r["drone_source"]}), grasp point {r["grasp_start_base"]} '
                                       + ('inside' if r['in_train_box'] else 'OUTSIDE') + ' the training box')]
        self._say('\n'.join(lines))


KEY_HELP = ('[policy keys] s start the policy | x stop it | b base input (L2 -> L1 -> L1_truth -> L2_imu -> L2_deploy) | '
            'm drone input (model / aruco) | f free run (rc / on / off) | i state | h help   (reset and drone motors '
            'off: in the scene terminal)')


def main():
    rclpy.init()
    node = None
    try:
        torch.set_num_threads(1)      # tiny tensors: one thread is faster than a pool
        node = RlPolicyNode()
        ex = SingleThreadedExecutor()
        ex.add_node(node)
        ex.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except Exception:                 # noqa: BLE001
        if rclpy.ok():
            raise
        # SIGTERM shut the context down while the executor was building its wait set (RCLError): a normal stop
    finally:
        if node is not None:
            if node.key_reader is not None:
                node.key_reader.restore()     # the terminal back to normal (echo, line input)
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
