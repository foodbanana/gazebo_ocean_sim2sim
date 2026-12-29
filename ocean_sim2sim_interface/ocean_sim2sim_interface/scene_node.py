"""Episode scene in Gazebo: the drone to grasp (Isaac Sim drone scene services).

  - After the boat has settled (spawn_delay sim seconds) spawn
      drone_anchor : model welded to the world, no collision (the point the drone is held at)
      drone        : the drone (ocean_sim2sim_gazebo/models/iris_075, Iris 0.75x as in Isaac Sim), held on the anchor by a
                     DetachableJoint = world-fixed hover (stand-in until the PX4 SITL drone)
    at  robot base position + Rz(base yaw) * drone_pos_base, level (yaw = base yaw).
    The robot base pose comes from the boat model pose (Gazebo OdometryPublisher on the boat) and the fixed joints
    boat_link -> robot_base_link in /robot_description, AVERAGED over base_average seconds (about one wave
    period): the drone stays fixed in the world while the boat moves on the waves, so it is placed relative
    to where the base is on average, not where a wave happened to put it (one instant was 3 cm too high).
  - /sim/drone_kill (std_srvs/Trigger): "motors off" = detach from the anchor, the drone falls
    (onto the gripper if it is held). Response message = JSON. Already off -> success False.
  - /sim/reset (std_srvs/Trigger): back to the episode start (Isaac Sim sim_reset.EpisodeReset):
      1. interface hold on (commands are checked but ignored)
      2. remove the drone and its anchor (also a drone held in the gripper)
      3. arm to init_pose and gripper open, smoothly in reset_arm_time (Gazebo has no joint teleport from ROS)
      4. new drone position (docs/drone_positions.md): the drone GRASP POINT in the level robot base frame (body
         origin = grasp point - Rz(yaw) drone_grasp_offset; offset 0 = the body origin, the UR5 / Iris setup)
         - use_drone_targets false: drone_pos_base + uniform +-drone_offset per axis
         - else with drone_positions_file (RB10): drone_point (a point name) or a draw from drone_groups (taking
           turns; box group: uniform in the box; named points: shuffled, one round at a time), only groups whose
           motions allow the scene's drone motion
         - else: next point of drone_targets_base (shuffled, one round at a time) + uniform +-drone_offset
         drone yaw relative to the base heading: drone_yaw_deg ([v] or [low, high] uniform; follow motions:
         drone_yaw_deg_follow, the drone camera has to see the tag). All draws from seed + reset count
         (same seed = same sequence; draw_index >= 0 replaces the reset count, to repeat placements). Labels in the response: distance from the training box, inside the safety
         filter box, reach map label, marker in the wrist camera view at the start pose.
         The draw is made before step 1: a bad drone_point / drone_groups refuses the reset with nothing changed.
      5. spawn anchor + drone there (mean robot base, as at the start), wait for "attached"
      6. hold off (gripper goal = open)
    Response message = JSON (seed, target, offsets, positions, sim seconds per phase, wall time).
    On failure success False and the hold stays on (commands ignored) until a reset succeeds.
  - PX4 staging (drone_mode px4, stage_lift > 0, approach_tol > 0; 2026-12-29): anchor + drone are spawned at the
    staging point stage_lift above the hover point (at least stage_min_z above the robot base) and the air start
    (PX4 restart, arm, release, settle) happens there, clear of the arm: the anchor is world-fixed, and during the
    10 - 20 s air start the boat drifts (wind) and heaves (waves) under it. At the hover point the upper arm and the
    fingers hit the held drone (K2: 5 of 6 resets), which broke the drone state or flipped it. stage_lift 0 = air
    start at the hover point (before).
  - PX4 approach (drone_mode px4, approach_tol > 0): after the air start the drone is not at the hover point relative
    to the boat (staging; wind: the boat drifts 1 - 2 m). The scene flies it there with the bridge reference mode
    follow and its own setpoints (/drone/px4/setpoint, 10 Hz sim): the hover point of the boat NOW (linear fit of the
    robot base over base_average s evaluated at the last sample: drift without the lag of a mean, waves averaged) +
    the boat drift velocity as feedforward + heading. Staged: first at the staging height to above the hover point,
    then down at stage_descent_speed. Done when the drone stays within approach_tol for 0.5 s, or has settled
    (moved less than approach_settle_speed relative to the hover point over approach_settle_window s, mean error
    below approach_max_error: steady wind keeps it a few cm downwind), at most approach_timeout s (ground truth,
    scene placement like the spawn; not part of what is evaluated). Without staging and already within
    approach_tol: nothing happens.
  - Start check (PX4): PX4 armed, drone position finite and within start_max_error of the hover point, else the reset
    fails (success False; the next reset removes the drone and restarts PX4). Sim time standing still for
    stall_timeout wall seconds while the scene waits also fails the reset (it waited forever before).
  - drone_motion follow (PX4, ocean_sim2sim_follow tag_follow_node): after the approach the scene sends the tag follow
    command (/drone/follow/cmd: mode follow_mode hold | sweep_y | sweep_x, offset of the hover point in the tag plate frame from
    robot_description, z = world hover height) and the bridge reference mode follow. tag_observe true (drone camera
    without follow): the follow node only watches the tag (mode observe). Mode off at every reset start.
  - drone_mode none: no drone at all (boat motion recordings, ocean_sim2sim_recording). The scene is ready once the
    boat has settled; /sim/reset only does steps 1, 3 and 6 (arm to init_pose, gripper open); /sim/drone_kill answers
    success False.
"""
import json
import math
import os
import random
import time
from collections import deque
import xml.etree.ElementTree as ET

import rclpy
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import Pose
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from builtin_interfaces.msg import Duration
from ros_gz_interfaces.msg import Entity
from ros_gz_interfaces.srv import DeleteEntity, SpawnEntity
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool, Empty, String
from std_srvs.srv import SetBool, Trigger
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
from nav_msgs.msg import Odometry

from ocean_sim2sim_interface.drone_positions import (Positions, body_from_grasp, draw_yaw_deg, marker_from_sdf,
                                                     marker_view, motion_label, occluder_mask, resolve_positions_file)

# Anchor = a non-static model welded to the world (as VRX's dock "platform"). The DetachableJoint does not
# attach to a <static> model (tested: the drone was not held).
ANCHOR_SDF = """<?xml version="1.0"?>
<sdf version="1.9"><model name="drone_anchor"><static>false</static>
  <link name="link"/>
  <joint name="world_joint" type="fixed"><parent>world</parent><child>link</child></joint>
</model></sdf>"""


# approach at the staging height: horizontal error below which the descent starts (the drone is clear of the arm there,
# the descent goes on correcting x, y)
STAGE_XY_TOL = 0.15
DESCENT_TAU = 0.5        # [s] the descent slows down exponentially over its last stage_descent_speed x DESCENT_TAU


# ---------------------------------------------------------------- small 3D helpers (no numpy needed)
def quat_to_mat(q):
    x, y, z, w = q
    return [[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
            [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
            [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]]


def rpy_to_mat(r, p, y):
    cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(y), math.sin(y)
    return [[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
            [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
            [-sp, cp * sr, cp * cr]]


def mat_to_quat(R):
    """3x3 (nested lists) -> (x, y, z, w)."""
    tr = R[0][0] + R[1][1] + R[2][2]
    if tr > 0:
        k = math.sqrt(tr + 1.0) * 2
        return ((R[2][1] - R[1][2]) / k, (R[0][2] - R[2][0]) / k, (R[1][0] - R[0][1]) / k, 0.25 * k)
    i = max(range(3), key=lambda a: R[a][a])
    j, l = (i + 1) % 3, (i + 2) % 3
    k = math.sqrt(1.0 + R[i][i] - R[j][j] - R[l][l]) * 2
    q = [0.0, 0.0, 0.0, 0.0]
    q[i] = 0.25 * k
    q[j] = (R[j][i] + R[i][j]) / k
    q[l] = (R[l][i] + R[i][l]) / k
    q[3] = (R[l][j] - R[j][l]) / k
    return tuple(q)


def mat_vec(R, v):
    return [sum(R[i][k] * v[k] for k in range(3)) for i in range(3)]


def mat_mul(A, B):
    return [[sum(A[i][k] * B[k][j] for k in range(3)) for j in range(3)] for i in range(3)]


def _wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


def fixed_chain(urdf_xml, parent, child):
    """Transform parent -> child through fixed joints of a URDF: (R, t)."""
    root = ET.fromstring(urdf_xml)
    by_child = {j.find('child').get('link'): j for j in root.findall('joint')}
    R, t = [[1, 0, 0], [0, 1, 0], [0, 0, 1]], [0.0, 0.0, 0.0]
    link = child
    while link != parent:
        j = by_child.get(link)
        if j is None:
            raise RuntimeError(f'{child} is not below {parent} in robot_description')
        if j.get('type') != 'fixed':
            raise RuntimeError(f'joint {j.get("name")} between {parent} and {child} is not fixed')
        o = j.find('origin')
        xyz = [float(v) for v in (o.get('xyz', '0 0 0') if o is not None else '0 0 0').split()]
        rpy = [float(v) for v in (o.get('rpy', '0 0 0') if o is not None else '0 0 0').split()]
        Rj = rpy_to_mat(*rpy)
        t = [a + b for a, b in zip(mat_vec(Rj, t), xyz)]        # T = Tj * T
        R = mat_mul(Rj, R)
        link = j.find('parent').get('link')
    return R, t


class SceneNode(Node):
    def __init__(self):
        super().__init__('ocean_sim2sim_scene')
        p = self.declare_parameter
        self.world = str(p('world', 'empty_ocean').value)
        self.boat_model = str(p('boat_model', 'wamv').value)
        self.boat_link = str(p('boat_link', 'wamv/base_link').value)
        self.base_link = str(p('robot_base_link', 'robot_mount').value)
        self.drone_pos_base = [float(v) for v in p('drone_pos_base', [0.60, 0.0, 0.738]).value]
        self.spawn_delay = float(p('spawn_delay', 3.0).value)
        self.base_average = float(p('base_average', 5.0).value)
        default_sdf = os.path.join(get_package_share_directory('ocean_sim2sim_gazebo'), 'models', 'iris_075', 'model.sdf')
        self.drone_sdf_path = str(p('drone_sdf', default_sdf).value)
        with open(self.drone_sdf_path) as f:
            self.drone_sdf = f.read()
        # reset
        self.arm_joints = list(p('arm_joints', rclpy.Parameter.Type.STRING_ARRAY).value)
        self.init_pose = [float(v) for v in p('init_pose', rclpy.Parameter.Type.DOUBLE_ARRAY).value]
        if len(self.init_pose) != len(self.arm_joints):
            raise RuntimeError(f'init_pose has {len(self.init_pose)} values for {len(self.arm_joints)} arm joints')
        self.gripper_joint = str(p('gripper_joint', 'rh_r1_joint').value)
        self.reset_arm_time = float(p('reset_arm_time', 2.0).value)
        # After a protective stop the arm may be pressed against the boat: moving straight to init_pose can drag it
        # along the deck and stop short (Isaac Sim teleports the arm, Gazebo cannot). Then go via this pose first.
        self.escape_pose = [float(v) for v in p('reset_escape_pose', [0.0, -1.5708, 1.5708, -1.5708, -1.5708, 0.0]).value]
        self.reset_arrive_tol = float(p('reset_arrive_tol', 0.02).value)     # [rad] arm must reach init_pose
        # open = this far inside the lower limit: a joint driven exactly onto its limit gets stuck in DART (interface
        # gripper.command_margin)
        self.gripper_open = float(p('gripper_open', 0.001).value)
        self.use_targets = bool(p('use_drone_targets', True).value)
        # drone positions = the drone grasp point (body frame offset drone_grasp_offset, launch drone preset)
        self.grasp_offset = [float(v) for v in p('drone_grasp_offset', [0.0, 0.0, 0.0]).value]
        pos_file = str(p('drone_positions_file', '').value)
        self.positions = Positions(resolve_positions_file(pos_file)) if pos_file else None
        p('drone_groups', ['A'])
        p('drone_point', '')
        # evaluation: the draw (grasp point in a box group, jitter, yaw, hover seed) of reset number draw_index instead of
        # the reset count, so the same placements can be repeated for several conditions (-1 = the reset count)
        p('draw_index', -1)
        p('drone_yaw_deg', [0.0])
        p('drone_yaw_deg_follow', [0.0])
        flat = [float(v) for v in (p('drone_targets_base', rclpy.Parameter.Type.DOUBLE_ARRAY).value or [])]
        names = list(p('drone_target_names', rclpy.Parameter.Type.STRING_ARRAY).value or [])
        if len(flat) != 3 * len(names) or (not names and self.positions is None):
            raise RuntimeError(f'drone_targets_base needs 3 values per name: {len(flat)} values, {len(names)} names '
                               '(or a drone_positions_file)')
        self.targets = [(n, flat[3 * i:3 * i + 3]) for i, n in enumerate(names)]
        self.drone_offset = float(p('drone_offset', 0.03).value)
        self.marker = marker_from_sdf(self.drone_sdf)       # None: no marker on this drone (no visibility label)
        self.T_cam = None                                   # wrist camera at init_pose (robot_description)
        self.view_mask = None                               # the gripper in the wrist image at init_pose (open)
        # drone: fixed = held on the world anchor (no flight); px4 = PX4 SITL flies it (ocean_sim2sim_drone px4_bridge
        # node). PX4 air start (docs/drone_px4.md): anchored -> PX4 restart (+ EKF wait) -> arm (Offboard) -> target
        # lifted by px4_release_lift -> release the anchor when the rotor thrust reaches px4_release_thrust -> target
        # back to the hover point -> settle_time -> drone motion (static / hover sine, Isaac Sim presets);
        # none = no drone (boat motion recordings)
        self.drone_mode = str(p('drone_mode', 'fixed').value)
        if self.drone_mode not in ('fixed', 'px4', 'none'):
            raise RuntimeError(f'drone_mode must be fixed, px4 or none: {self.drone_mode}')
        self.px4_lift = float(p('px4_release_lift', 0.10).value)
        self.px4_release_thrust = float(p('px4_release_thrust', 0.8 * 9.81).value)
        self.px4_release_timeout = float(p('px4_release_timeout', 20.0).value)
        self.settle_time = float(p('settle_time', 5.0).value)
        self.drone_motion = str(p('drone_motion', 'static').value)
        if self.drone_motion not in ('static', 'hover', 'rc', 'follow'):
            raise RuntimeError(f'drone_motion must be static, hover, rc (transmitter, static reference) or follow (tag '
                               f'follow): {self.drone_motion}')
        self.follow_mode = str(p('follow_mode', 'hold').value)
        if self.follow_mode not in ('hold', 'sweep_y', 'sweep_x', 'sweep'):
            raise RuntimeError(f'follow_mode must be hold, sweep_y (old name sweep) or sweep_x: {self.follow_mode}')
        self.tag_observe = bool(p('tag_observe', False).value)
        self.tag_link = str(p('tag_link', 'apriltag_frame').value)
        self.approach_tol = float(p('approach_tol', 0.05).value)
        self.approach_timeout = float(p('approach_timeout', 30.0).value)
        # approach also done when "settled": over the last approach_settle_window s the drone moved less than
        # approach_settle_speed relative to the hover point and its mean error is below approach_max_error (steady wind
        # keeps the PX4 drone a few cm downwind: 5 - 9 cm at 3 m/s, never within approach_tol; after the release it is
        # blown up to 0.85 m away and comes back over 20 - 30 s, so a looser error accepted it still 13 cm off)
        self.approach_settle_speed = float(p('approach_settle_speed', 0.02).value)
        self.approach_settle_window = float(p('approach_settle_window', 2.0).value)
        self.approach_max_error = float(p('approach_max_error', 0.08).value)
        # PX4 staging: the air start (anchored PX4 restart 10 - 20 s, release, settle) happens stage_lift above the hover
        # point, at least stage_min_z above the robot base (level base frame; the arm at init_pose is at most 0.87 m
        # high, the drone reaches 0.05 m below its body origin). The anchor is world-fixed while the boat drifts and
        # heaves under it: at the hover point the upper arm and the fingers hit the held drone (K2 waves 0.3 + wind
        # 3 m/s: 5 of 6 resets; stiff contact -> exploded drone state or PX4 roll failure). Then the approach flies to
        # above the hover point at the staging height and descends at stage_descent_speed. stage_lift 0: air start at
        # the hover point (before 2026-12-29). Needs the approach (approach_tol > 0).
        self.stage_lift = float(p('stage_lift', 0.30).value)
        self.stage_min_z = float(p('stage_min_z', 1.25).value)
        self.stage_descent_speed = float(p('stage_descent_speed', 0.3).value)
        # before the episode starts: PX4 armed, drone position finite and within start_max_error of the hover point,
        # else the reset fails (the next reset removes the drone and restarts PX4)
        self.start_max_error = float(p('start_max_error', 0.5).value)
        # sim time not advancing for stall_timeout wall seconds while the scene waits: the reset fails (0 = wait forever)
        self.stall_timeout = float(p('stall_timeout', 30.0).value)
        self.hover_preset = str(p('hover_preset', 'mid').value)
        self.px4_state = None
        seed = int(p('seed', -1).value)
        self.seed = seed if seed >= 0 else int(time.time())   # -1: start time (different every session, as Isaac Sim)
        self.reset_count = 0
        self.order = []               # target indices left in this round
        self.round = 0
        self.busy = False

        self.cb = ReentrantCallbackGroup()
        self.base_hist = deque(maxlen=5000)   # (sim t, robot base position, base yaw) from the boat odometry
        self.base_offset = None        # (R, t) boat_link -> robot base
        self.tag_offset = None         # (R, t) boat_link -> tag plate frame (None: no tag in robot_description)
        self.attached = None           # from /drone/state
        self.spawned = False
        self.start_time = None

        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(String, '/robot_description', self._on_description, latched)
        # arm state for the reset: protective stop (go via the escape pose first) and arrival check
        self.q_arm, self.protective_stop = {}, False
        self.t_js = None                  # wall time of the last /joint_states (arm controllers up)
        self.create_subscription(JointState, '/joint_states', self._on_joint_states, 10, callback_group=self.cb)
        self.create_subscription(Bool, '/protective_stop', lambda m: setattr(self, 'protective_stop', m.data), 10,
                                 callback_group=self.cb)
        self.create_subscription(Odometry, '/sim/boat_odometry', self._on_boat_odometry, 10)
        self.create_subscription(String, '/drone/state', self._on_drone_state, 10)
        self.pub_detach = self.create_publisher(Empty, '/drone/detach', 10)
        self.pub_attach = self.create_publisher(Empty, '/drone/attach', 10)
        self.spawn_cli = self.create_client(SpawnEntity, f'/world/{self.world}/create', callback_group=self.cb)
        self.delete_cli = self.create_client(DeleteEntity, f'/world/{self.world}/remove', callback_group=self.cb)
        self.hold_cli = self.create_client(SetBool, '/ocean_sim2sim/hold', callback_group=self.cb)
        self.pub_arm = self.create_publisher(JointTrajectory, '/arm_controller/joint_trajectory', 10)
        self.pub_grip = self.create_publisher(JointTrajectory, '/gripper_controller/joint_trajectory', 10)
        self.create_service(Trigger, '/sim/drone_kill', self._on_kill, callback_group=self.cb)
        if self.drone_mode == 'px4':
            self.create_subscription(String, '/drone/px4/state', self._on_px4_state, 10, callback_group=self.cb)
            self.px4_cli = {n: self.create_client(Trigger, f'/drone/px4/{n}', callback_group=self.cb)
                            for n in ('restart', 'arm', 'kill')}
            self.pub_ref = self.create_publisher(String, '/drone/px4/reference_cmd', 10)
            self.pub_follow = self.create_publisher(String, '/drone/follow/cmd', 10)
            self.pub_sp = self.create_publisher(String, '/drone/px4/setpoint', 10)
        self.create_service(Trigger, '/sim/reset', self._on_reset, callback_group=self.cb)
        self.get_logger().info(f'seed {self.seed}, '
                               + (f'drone positions {self.positions.path} (groups {sorted(self.positions.groups)}, '
                                  f'{len(self.positions.points)} named points)' if self.positions
                                  else f'{len(self.targets)} drone targets')
                               + ('' if self.use_targets else ' (not used: drone_pos_base)')
                               + f', grasp offset {self.grasp_offset}'
                               + f', offset +-{self.drone_offset} m, init_pose {self.init_pose}')
        self.timer = self.create_timer(0.5, self._spawn_when_ready, callback_group=self.cb)
        # /base/odom (Isaac Sim ros2_iface.yaml base: odom_topic /base/odom, odom_hz 30, odom_frame_id odom)
        self.base_state, self.odom_origin, self.odom_last_tick = None, None, None
        self.odom_hz = float(p('odom_hz', 30.0).value)
        self.odom_frame_id = str(p('odom_frame_id', 'odom').value)
        self.pub_odom = self.create_publisher(Odometry, str(p('odom_topic', '/base/odom').value), 10)


    # ---------------------------------------------------------------- inputs
    def _on_description(self, msg):
        self.base_offset = fixed_chain(msg.data, self.boat_link, self.base_link)
        if self.positions is not None and self.positions.view and self.marker is not None:
            from ocean_sim2sim_interface.kinematics import Chain
            try:
                c = Chain(msg.data, self.base_link, self.positions.view['camera_link'])
                q = dict(zip(self.arm_joints, self.init_pose))
                q[self.gripper_joint] = self.gripper_open
                self.T_cam = c.fk([q.get(j, 0.0) for j in c.joints])
                self.view_mask, skipped = occluder_mask(msg.data, self.base_link, self.positions.view['camera_link'],
                                                        q, self.positions.view)
                self.get_logger().info(f'marker view label: gripper in {self.view_mask.mean() * 100:.1f} % of the '
                                       f'wrist image at init_pose' + (f' (skipped visuals {skipped})' if skipped else ''))
            except (ValueError, KeyError, OSError) as e:
                self.get_logger().warn(f'no marker view label: {e}')
                self.T_cam = None
        try:
            self.tag_offset = fixed_chain(msg.data, self.boat_link, self.tag_link)
        except RuntimeError:
            self.tag_offset = None
        if self.drone_motion == 'follow' and self.tag_offset is None:
            self.get_logger().error(f'drone_motion follow: no {self.tag_link} below {self.boat_link} in '
                                    'robot_description (xacro apriltag:=true)')

    def _on_boat_odometry(self, msg):
        if self.base_offset is None:
            return
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        R_boat = quat_to_mat([q.x, q.y, q.z, q.w])
        R_off, t_off = self.base_offset
        base = [a + b for a, b in zip([p.x, p.y, p.z], mat_vec(R_boat, t_off))]
        R_base = mat_mul(R_boat, R_off)
        yaw = math.atan2(R_base[1][0], R_base[0][0])        # level frame: only the base heading
        t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        self.base_hist.append((t, base, yaw))
        w = msg.twist.twist.angular
        v = msg.twist.twist.linear
        # /base/odom ticks (1/odom_hz grid) up to this message, with the boat state of the previous message (at or
        # before the tick: zero-order hold, boat odometry 50 Hz). Driven by the messages, no timer (none missed)
        ns = msg.header.stamp.sec * 1_000_000_000 + msg.header.stamp.nanosec
        k_now = ns * int(self.odom_hz) // 1_000_000_000 if self.odom_hz == int(self.odom_hz) else int(ns * self.odom_hz // 1e9)
        if self.base_state is not None and self.odom_origin is not None:
            k0 = k_now if self.odom_last_tick is None else self.odom_last_tick + 1
            for k in range(max(k0, k_now - 3), k_now + 1):
                self._publish_odom(k)
            self.odom_last_tick = k_now
        self.base_state = (t, base, R_base, R_boat, [v.x, v.y, v.z], [w.x, w.y, w.z])

    # ---------------------------------------------------------------- /base/odom (Isaac Sim moving base topic)
    def _odom_origin(self):
        """Episode start = odom origin (Isaac Sim: the base start pose; its base starts moving at the end of the reset)."""
        if self.base_state is not None:
            self.odom_origin = (list(self.base_state[1]), [row[:] for row in self.base_state[2]])

    def _publish_odom(self, k):
        """nav_msgs/Odometry at odom_hz (Isaac ros2_iface.yaml base): frame odom = robot base pose at the episode start,
        child = robot base (robot_mount, as Isaac's Stewart top plate centre = robot base spot), pose = R0^T (p - p0),
        R0^T R, twist in the child frame. Pose from the latest boat odometry (50 Hz, zero-order hold), stamp = sim time
        on a 1/odom_hz multiple."""
        tick = int(round(k * 1e9 / self.odom_hz))            # stamp = k / odom_hz [ns]
        _, p, R, R_boat, v_b, w_b = self.base_state
        p0, R0 = self.odom_origin
        R0T = [[R0[j][i] for j in range(3)] for i in range(3)]
        po = mat_vec(R0T, [a - b for a, b in zip(p, p0)])
        Ro = mat_mul(R0T, R)
        # boat odometry twist is in the boat body frame -> robot base frame: v_base = R_off^T (v + w x t_off), w_base = R_off^T w
        R_off, t_off = self.base_offset
        wxt = [w_b[1] * t_off[2] - w_b[2] * t_off[1], w_b[2] * t_off[0] - w_b[0] * t_off[2], w_b[0] * t_off[1] - w_b[1] * t_off[0]]
        R_offT = [[R_off[j][i] for j in range(3)] for i in range(3)]
        vc = mat_vec(R_offT, [a + b for a, b in zip(v_b, wxt)])
        wc = mat_vec(R_offT, w_b)
        m = Odometry()
        m.header.stamp.sec, m.header.stamp.nanosec = int(tick // 1_000_000_000), int(tick % 1_000_000_000)
        m.header.frame_id, m.child_frame_id = self.odom_frame_id, self.base_link
        m.pose.pose.position.x, m.pose.pose.position.y, m.pose.pose.position.z = map(float, po)
        qx, qy, qz, qw = mat_to_quat(Ro)
        m.pose.pose.orientation.x, m.pose.pose.orientation.y = qx, qy
        m.pose.pose.orientation.z, m.pose.pose.orientation.w = qz, qw
        m.twist.twist.linear.x, m.twist.twist.linear.y, m.twist.twist.linear.z = map(float, vc)
        m.twist.twist.angular.x, m.twist.twist.angular.y, m.twist.twist.angular.z = map(float, wc)
        self.pub_odom.publish(m)

    def _on_drone_state(self, msg):
        self.attached = (msg.data == 'attached')

    def _on_px4_state(self, msg):
        self.px4_state = json.loads(msg.data)

    # ---------------------------------------------------------------- PX4 drone
    def _px4_call(self, name, timeout=180.0):
        cli = self.px4_cli[name]
        if not cli.wait_for_service(timeout_sec=10.0):
            raise RuntimeError(f'/drone/px4/{name} not available (px4_bridge node, drone_mode px4)')
        fut = cli.call_async(Trigger.Request())
        t0 = time.time()
        while not fut.done():
            if time.time() - t0 > timeout:
                raise RuntimeError(f'/drone/px4/{name}: no answer in {timeout:g} s')
            time.sleep(0.01)
        res = fut.result()
        if not res.success:
            raise RuntimeError(f'/drone/px4/{name} failed: {res.message[:300]}')
        return json.loads(res.message) if res.message.startswith('{') else res.message

    def _px4_reference(self, mode, p0, preset=None, seed=None, ready=True, yaw=None):
        cmd = {'mode': mode, 'p0': [float(v) for v in p0], 'ready': bool(ready)}
        if yaw is not None:
            cmd['yaw'] = float(yaw)
        if preset is not None:
            cmd['preset'] = preset
        if seed is not None:
            cmd['seed'] = int(seed)
        self.pub_ref.publish(String(data=json.dumps(cmd)))
        return cmd

    def _follow_cmd(self, cmd):
        if self.drone_mode == 'px4':
            self.pub_follow.publish(String(data=json.dumps(cmd)))
        return cmd

    def follow_offset(self, pos_base, dyaw=0.0):
        """Hover point pos_base (level robot base frame) in the level tag plate frame: (offset [dx, dy], yaw offset =
        drone heading - tag heading), from the fixed chains boat -> robot base and boat -> tag. dyaw: drone yaw
        relative to the base heading."""
        (R_b, t_b), (R_t, t_t) = self.base_offset, self.tag_offset
        psi_b, psi_t = math.atan2(R_b[1][0], R_b[0][0]), math.atan2(R_t[1][0], R_t[0][0])
        cb, sb = math.cos(psi_b), math.sin(psi_b)
        h = [t_b[0] + cb * pos_base[0] - sb * pos_base[1], t_b[1] + sb * pos_base[0] + cb * pos_base[1]]
        d = [h[0] - t_t[0], h[1] - t_t[1]]
        ct, st = math.cos(psi_t), math.sin(psi_t)
        return [ct * d[0] + st * d[1], -st * d[0] + ct * d[1]], psi_b + dyaw - psi_t

    def _hover_point_now(self, pos_base, dyaw=0.0):
        """Hover point of the boat now (fit_base), its velocity (boat drift + yaw rate) and the drone heading (base
        heading + dyaw)."""
        (base, yaw), (vx, vy, r) = self.fit_base(rates=True)
        c, s = math.cos(yaw), math.sin(yaw)
        ox, oy = c * pos_base[0] - s * pos_base[1], s * pos_base[0] + c * pos_base[1]
        return [base[0] + ox, base[1] + oy, base[2] + pos_base[2]], [vx - r * oy, vy + r * ox, 0.0], _wrap(yaw + dyaw)

    def _settled(self, hist):
        """Mean error over hist [(t, rel)] if it covers approach_settle_window and the drone moved less than
        approach_settle_speed relative to the hover point over it, else None."""
        if not hist or hist[-1][0] - hist[0][0] < 0.95 * self.approach_settle_window:
            return None
        (t_a, r_a), (t_b, r_b) = hist[0], hist[-1]
        if math.dist(r_a, r_b) / (t_b - t_a) >= self.approach_settle_speed:
            return None
        return sum(math.sqrt(sum(c * c for c in r)) for _, r in hist) / len(hist)

    def _approach(self, pos_base, p, yaw, dyaw=0.0, hover_z=None):
        """Fly the drone to the hover point of the boat now (scene setpoints with the drift as feedforward). p: where
        it hovers now (world, the release point), hover_z: world height of the hover point (None: p[2]). Staged
        (hover_z below p[2]): 1. at the height p[2] to above the hover point (horizontal error below
        STAGE_XY_TOL for 0.5 s, or settled, or half the timeout), 2. down at stage_descent_speed. Done when the
        drone stays within approach_tol for 0.5 s or has settled within approach_max_error (_settled), at most
        approach_timeout s. Returns (target, yaw, info)."""
        t0 = self.now()
        hz = p[2] if hover_z is None else hover_z
        staged = p[2] - hz > 1e-3
        q, v, qyaw = self._hover_point_now(pos_base, dyaw)
        q[2] = hz
        tp = (self.px4_state or {}).get('true_position')
        err = None if tp is None else math.dist(tp, q)
        info = {'start_error': None if err is None else round(err, 4), 'drift': [round(a, 4) for a in v[:2]],
                'staged': staged}
        if not staged and err is not None and err < self.approach_tol and abs(_wrap(qyaw - yaw)) < math.radians(2.0):
            info.update(needed=False, error=round(err, 4), sim_s=0.0, done='tol')
            return p, yaw, info
        self._px4_reference('follow', p, ready=False, yaw=yaw)
        phase, t_phase, t_in, hist, done, rel = ('above' if staged else 'hover'), t0, None, deque(), 'timeout', None
        z_sp, t_prev = p[2], t0
        while True:
            q, v, qyaw = self._hover_point_now(pos_base, dyaw)
            now = self.now()
            if phase == 'above':
                q[2] = p[2]
            elif phase == 'descend':
                # stage_descent_speed, slowing down over the last part (time constant DESCENT_TAU): a ramp that stopped
                # at full speed went 4.4 cm below the hover point (fingertips 5 cm below the lowest drone)
                vz = min(self.stage_descent_speed, (z_sp - hz) / DESCENT_TAU)
                z_sp = max(hz, z_sp - vz * (now - t_prev))
                if z_sp - hz < 0.002:
                    z_sp, vz = hz, 0.0
                q[2], v[2] = z_sp, -vz
            else:
                q[2] = hz
            t_prev = now
            self.pub_sp.publish(String(data=json.dumps({'t': now, 'p': q, 'v': v, 'yaw': qyaw})))
            tp = (self.px4_state or {}).get('true_position')
            if tp is not None:
                rel = [a - b for a, b in zip(tp, q)]
                if phase == 'above':
                    rel[2] = 0.0                          # height: holding the staging height
                err = math.sqrt(sum(c * c for c in rel))
                hist.append((now, rel))
                while now - hist[0][0] > self.approach_settle_window:
                    hist.popleft()
            settled = self._settled(hist)
            tol = STAGE_XY_TOL if phase == 'above' else self.approach_tol
            if err is not None and err < tol:
                t_in = now if t_in is None else t_in
            else:
                t_in = None
            in_tol = t_in is not None and now - t_in >= 0.5
            if phase == 'above':
                if in_tol or settled is not None or now - t0 > 0.5 * self.approach_timeout:
                    info['above_s'] = round(now - t0, 2)
                    phase, t_phase, t_in = 'descend', now, None
                    hist.clear()
            elif phase == 'descend':
                if z_sp <= hz:
                    info['descend_s'] = round(now - t_phase, 2)
                    phase, t_phase, t_in = 'hover', now, None
                    hist.clear()
            elif in_tol:
                done = 'tol'
                break
            elif settled is not None and settled < self.approach_max_error:
                done = 'settled'
                break
            if now - t0 > self.approach_timeout:
                self.get_logger().warn(f'approach: drone still {err} m from the hover point after '
                                       f'{self.approach_timeout:g} s (phase {phase}, going on)')
                info['timeout'] = True
                break
            self.wait_sim(0.1)
        info.update(needed=True, done=done, error=None if err is None else round(err, 4),
                    offset=None if rel is None else [round(c, 4) for c in rel], sim_s=round(self.now() - t0, 2))
        return q, qyaw, info

    @staticmethod
    def _approach_text(px4):
        """', approach <done> in <s> s, error <m> m' for the reset log (empty without an approach)."""
        a = (px4 or {}).get('approach')
        if not a:
            return ''
        if not a.get('needed'):
            return f', no approach (error {a.get("error")} m)'
        return f', approach {a.get("done")} in {a.get("sim_s")} s, error {a.get("error")} m'

    def _check_start(self, pos_base, q, dyaw=0.0):
        """Before the episode: PX4 armed, drone position finite and within start_max_error of the hover point q (world;
        x, y followed to the boat now, height q[2]). Raises otherwise (the reset fails, the next one starts over)."""
        st = self.px4_state or {}
        tp = st.get('true_position')
        if not st.get('armed'):
            raise RuntimeError(f'drone not ready for the episode: PX4 not armed (mode {st.get("mode")}, '
                               f'messages {st.get("statustext")})')
        if tp is None or not all(math.isfinite(c) for c in tp):
            raise RuntimeError(f'drone not ready for the episode: position {tp}')
        if pos_base is not None:
            h, _, _ = self._hover_point_now(pos_base, dyaw)
            q = [h[0], h[1], q[2]]
        err = math.dist(tp, q)
        if err > self.start_max_error:
            raise RuntimeError(f'drone not ready for the episode: {err:.3g} m from the hover point '
                               f'(start_max_error {self.start_max_error:g})')
        return round(err, 4)

    def _px4_start(self, pos, motion_seed, phases, pos_base=None, yaw=None, dyaw=0.0, hover_z=None):
        """Air start of the anchored drone at pos (world; pos_base: the hover point = its body origin in the level base
        frame, yaw: its heading, dyaw: relative to the base heading, hover_z: world height of the hover point when pos
        is the staging point above it). Returns info for the response."""
        t = self.now()
        r = self._px4_call('restart')
        phases['px4_restart'], t = self.now() - t, self.now()
        self._px4_call('arm')
        phases['px4_arm'], t = self.now() - t, self.now()
        p = list(pos)
        self._px4_reference('static', [p[0], p[1], p[2] + self.px4_lift], ready=False)   # no CLI / transmitter yet
        if not self.wait_sim(self.px4_release_timeout,
                             until=lambda: (self.px4_state or {}).get('thrust_sum', 0.0) >= self.px4_release_thrust):
            raise RuntimeError(f'PX4 thrust did not reach {self.px4_release_thrust:.2f} N in {self.px4_release_timeout:g} s '
                               f'(state {self.px4_state and self.px4_state.get("thrust_sum")})')
        thrust = self.px4_state['thrust_sum']
        self.pub_detach.publish(Empty())
        self._px4_reference('static', p, ready=False)
        if not self.wait_sim(2.0, until=lambda: self.attached is False):
            raise RuntimeError('drone did not report "detached" after the release')
        phases['px4_release'], t = self.now() - t, self.now()
        self.wait_sim(self.settle_time)
        phases['settle'], t = self.now() - t, self.now()
        st = self.px4_state or {}
        err = [round(a - b, 4) for a, b in zip(st.get('true_position', p), p)]
        approach = None
        if pos_base is not None and self.approach_tol > 0:
            p, yaw, approach = self._approach(pos_base, p, yaw, dyaw, hover_z)
            phases['approach'], t = self.now() - t, self.now()
        start_error = self._check_start(pos_base if self.approach_tol > 0 else None, p, dyaw)
        follow = None
        if self.drone_motion == 'hover':
            ref = self._px4_reference('hover', p, self.hover_preset, motion_seed)
        elif self.drone_motion == 'follow':
            ref = self._px4_reference('follow', p, yaw=yaw)
            off, yaw_off = self.follow_offset(pos_base, dyaw)
            follow = self._follow_cmd({'mode': self.follow_mode, 'offset_tag': [round(v, 5) for v in off],
                                       'yaw_offset': round(yaw_off, 6), 'z': float(p[2]),
                                       'p_start': [float(v) for v in p], 'yaw_start': float(yaw)})
        else:
            ref = self._px4_reference('static', p)
        if self.drone_motion != 'follow' and self.tag_observe:
            follow = self._follow_cmd({'mode': 'observe'})
        return {'px4_run_dir': os.path.basename(r.get('run_dir', '')) if isinstance(r, dict) else None,
                'release_thrust_n': round(thrust, 3), 'settle_error': err, 'approach': approach,
                'start_error': start_error, 'drone_ref': ref, 'follow': follow}

    # ---------------------------------------------------------------- scene
    def mean_base(self):
        """Robot base position and yaw averaged over the last base_average seconds."""
        t_end = self.base_hist[-1][0]
        win = [h for h in self.base_hist if h[0] >= t_end - self.base_average]
        base = [sum(h[1][k] for h in win) / len(win) for k in range(3)]
        yaw = math.atan2(sum(math.sin(h[2]) for h in win), sum(math.cos(h[2]) for h in win))
        return base, yaw

    def fit_base(self, rates=False):
        """Robot base position and yaw NOW: linear fit over the last base_average seconds evaluated at the last sample
        (x, y, yaw: drift without the lag of a mean; z: mean). rates: also (vx, vy, yaw rate) = the fitted slopes."""
        t_end = self.base_hist[-1][0]
        win = [h for h in self.base_hist if h[0] >= t_end - self.base_average]
        if len(win) < 3:
            return (self.mean_base(), (0.0, 0.0, 0.0)) if rates else self.mean_base()
        ts = [h[0] - t_end for h in win]
        mt = sum(ts) / len(ts)
        stt = sum((a - mt) ** 2 for a in ts) or 1e-9
        yaws, prev = [], None
        for h in win:                                   # unwrap
            y = h[2] if prev is None else prev + _wrap(h[2] - prev)
            yaws.append(y)
            prev = y

        def slope(vals):
            mv = sum(vals) / len(vals)
            return sum((a - mt) * (v - mv) for a, v in zip(ts, vals)) / stt

        def at_end(vals):
            return sum(vals) / len(vals) - slope(vals) * mt
        xs, ys = [h[1][0] for h in win], [h[1][1] for h in win]
        base = [at_end(xs), at_end(ys), sum(h[1][2] for h in win) / len(win)]
        if rates:
            return (base, _wrap(at_end(yaws))), (slope(xs), slope(ys), slope(yaws))
        return base, _wrap(at_end(yaws))

    def drone_world_pose(self, pos_base, fit=False):
        """World pose for a drone position given in the (level, averaged) robot base frame (fit: base now, fit_base)."""
        base, yaw = self.fit_base() if fit else self.mean_base()
        c, s = math.cos(yaw), math.sin(yaw)
        x, y, z = pos_base
        return [base[0] + c * x - s * y, base[1] + s * x + c * y, base[2] + z], yaw, base

    def staging(self):
        """True when the PX4 air start happens above the hover point (stage_lift > 0, approach on)."""
        return self.drone_mode == 'px4' and self.stage_lift > 0 and self.approach_tol > 0

    def place_drone(self, body, dyaw=0.0):
        """Spawn anchor + drone for the hover point body (level robot base frame, mean base; heading base yaw + dyaw):
        at the hover point, or with staging() at the staging point above it. Returns (hover world position, yaw, mean
        base, spawn world position)."""
        pos, yaw, base = self.drone_world_pose(body)
        yaw = _wrap(yaw + dyaw)
        spawn = list(pos)
        if self.staging():
            spawn[2] = base[2] + max(body[2] + self.stage_lift, self.stage_min_z)
        self._spawn('drone_anchor', ANCHOR_SDF, spawn, yaw)
        self._spawn('drone', self.drone_sdf, spawn, yaw)
        return pos, yaw, base, spawn

    def _spawn(self, name, sdf, pos, yaw):
        req = SpawnEntity.Request()
        req.entity_factory.name = name
        req.entity_factory.sdf = sdf
        req.entity_factory.allow_renaming = False
        pose = Pose()
        pose.position.x, pose.position.y, pose.position.z = pos
        pose.orientation.z, pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        req.entity_factory.pose = pose
        res = self.spawn_cli.call(req)
        if not res.success:
            raise RuntimeError(f'spawning {name} failed')

    def _spawn_when_ready(self):
        if self.spawned or not self.base_hist:
            return
        now = self.get_clock().now().nanoseconds * 1e-9
        if self.start_time is None:
            self.start_time = now
        # let the boat settle, then average the base over base_average seconds
        if now - self.start_time < self.spawn_delay + self.base_average or not self.spawn_cli.service_is_ready():
            return
        if self.busy:
            return
        self.busy = True                  # a /sim/reset now would race with this spawn: it answers "not ready"
        self.timer.cancel()
        if self.drone_mode == 'none':
            base, _ = self.mean_base()
            self._odom_origin()
            self.spawned = True           # scene ready: /sim/reset accepted
            self.busy = False
            self.get_logger().info(f'scene ready without a drone (drone_mode none), mean robot base over '
                                   f'{self.base_average:g} s ({base[0]:.3f}, {base[1]:.3f}, {base[2]:.3f})')
            return
        try:
            body = [float(v) for v in body_from_grasp(self.drone_pos_base, 0.0, self.grasp_offset)]
            pos, yaw, base, spawn = self.place_drone(body)
            self.wait_sim(2.0, until=lambda: self.attached is True)
            if self.drone_mode == 'px4':
                ph = {}
                px4 = self._px4_start(spawn, self.seed + 1_000_000, ph, body, yaw, hover_z=pos[2])
                self.get_logger().info(f'PX4 drone flying: {px4}, phases {ph}')
            self._odom_origin()
            self.spawned = True           # only now: /sim/reset and /sim/drone_kill are accepted
        except RuntimeError as e:
            # accept /sim/reset anyway: it removes this drone and starts over
            self._odom_origin()
            self.spawned = True
            self.get_logger().error(f'first drone start failed: {e} - call /sim/reset')
            return
        finally:
            self.busy = False
        self.get_logger().info(
            f'drone at world ({pos[0]:.3f}, {pos[1]:.3f}, {pos[2]:.3f}) yaw {math.degrees(yaw):.1f} deg = '
            f'mean robot base over {self.base_average:g} s ({base[0]:.3f}, {base[1]:.3f}, {base[2]:.3f}) '
            f'+ body {[round(v, 4) for v in body]} (base frame, level; grasp point {self.drone_pos_base})')

    # ---------------------------------------------------------------- reset
    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def wait_sim(self, sec, until=None):
        """Wait sec sim seconds (or until until() is true). Returns True if until() became true. Sim time standing
        still for stall_timeout wall seconds raises (a drone wedged in the arm once stopped Gazebo: the reset waited
        forever, 2026-12-28)."""
        t0 = self.now()
        t_last, w_last = t0, time.time()
        while rclpy.ok() and self.now() - t0 < sec:
            if until is not None and until():
                return True
            time.sleep(0.005)
            t = self.now()
            if t != t_last:
                t_last, w_last = t, time.time()
            elif self.stall_timeout > 0 and time.time() - w_last > self.stall_timeout:
                raise RuntimeError(f'sim time stalled at {t:.3f} s for {self.stall_timeout:g} s wall (Gazebo stuck?)')
        return until is not None and until()

    def _hold(self, on):
        if not self.hold_cli.wait_for_service(timeout_sec=5.0):
            raise RuntimeError('/ocean_sim2sim/hold not available (interface node)')
        if not self.hold_cli.call(SetBool.Request(data=on)).success:
            raise RuntimeError(f'interface hold {on} failed')

    def _delete(self, name):
        req = DeleteEntity.Request()
        req.entity.name = name
        req.entity.type = Entity.MODEL
        return self.delete_cli.call(req).success     # False if it does not exist

    def _move_joints(self, pub, joints, q, sec):
        traj = JointTrajectory()          # stamp 0 = start now, from the current desired state
        traj.joint_names = joints
        s = int(sec)
        traj.points = [JointTrajectoryPoint(positions=[float(v) for v in q],
                                            time_from_start=Duration(sec=s, nanosec=int((sec - s) * 1e9)))]
        pub.publish(traj)

    def draw_drone(self, k):
        """Drone placement for reset number k (module docstring step 4): dict with the grasp point and body origin
        (level base frame), yaw relative to the base heading [rad], names and labels. Raises ValueError on a bad
        drone_point / drone_groups (nothing changed yet)."""
        # read now: tools switch these at run time (ros2 param set), e.g. the grasp demo: targets off + offset 0
        gp = self.get_parameter
        self.use_targets = bool(gp('use_drone_targets').value)
        self.drone_offset = float(gp('drone_offset').value)
        self.drone_pos_base = [float(v) for v in gp('drone_pos_base').value]
        motion = motion_label(self.drone_mode, self.drone_motion, self.follow_mode)
        group = None
        if not self.use_targets:
            name, target = 'drone_pos_base', list(self.drone_pos_base)
            rng = random.Random(self.seed + k)
            jitter = [rng.uniform(-self.drone_offset, self.drone_offset) for _ in range(3)]
        elif self.positions is not None:
            group, name, target, jitter = self.positions.draw(
                list(gp('drone_groups').value), str(gp('drone_point').value), motion, self.seed, k)
        else:
            if not self.order:
                self.order = list(range(len(self.targets)))
                random.Random(self.seed * 1000 + self.round).shuffle(self.order)
                self.round += 1
            name, target = self.targets[self.order.pop(0)]
            rng = random.Random(self.seed + k)
            jitter = [rng.uniform(-self.drone_offset, self.drone_offset) for _ in range(3)]
        spec = gp('drone_yaw_deg_follow' if motion.startswith('follow') else 'drone_yaw_deg').value
        dyaw = math.radians(draw_yaw_deg(spec, self.seed, k))
        grasp = [a + b for a, b in zip(target, jitter)]
        body = [float(v) for v in body_from_grasp(grasp, dyaw, self.grasp_offset)]
        labels = None
        if self.positions is not None:
            labels = self.positions.labels(grasp, name if group is not None else None)
            if self.T_cam is not None:
                v = marker_view(self.T_cam, body, dyaw, self.marker, self.positions.view, self.view_mask)
                labels.update(visible=v['visible'], marker_occluded=v['occluded'], marker_px=v['marker_px'],
                              marker_depth=v['depth'], marker_angle_deg=v['angle_deg'])
        return {'group': group, 'name': name, 'target': target, 'jitter': jitter, 'grasp': grasp, 'body': body,
                'dyaw': dyaw, 'motion': motion, 'labels': labels}

    def _on_joint_states(self, m):
        self.q_arm.update(zip(m.name, m.position))
        self.t_js = time.time()

    def arm_not_ready(self):
        """Why the arm cannot be reset now (None = ready): /joint_states of all arm joints within the last 1 s wall.
        Checked BEFORE anything changes: the controllers can come up a minute late (spawner waits 60 s when a
        controller_manager answer is lost), and a reset before that removed the drone and then failed (2026-11-04)."""
        missing = [j for j in self.arm_joints if j not in self.q_arm]
        if self.t_js is None or missing:
            return f'arm controllers not up yet (no /joint_states for {missing or self.arm_joints})'
        if time.time() - self.t_js > 1.0:
            return f'/joint_states stale for {time.time() - self.t_js:.1f} s (arm controllers / sim stopped?)'
        return None

    def _on_reset(self, req, res):
        why = ('scene not ready yet (boat settling / drone not spawned)' if not self.spawned else 'reset already running' if self.busy
               else self.arm_not_ready())
        seed = int(self.get_parameter('seed').value)
        if seed >= 0:                     # set at run time: takes effect at this reset
            self.seed = seed
        di = int(self.get_parameter('draw_index').value)
        k = di if di >= 0 else self.reset_count
        self.hover_preset = str(self.get_parameter('hover_preset').value)   # may be set at run time (evaluation)
        fm = str(self.get_parameter('follow_mode').value)                    # the same
        if fm in ('hold', 'sweep_y', 'sweep_x', 'sweep'):
            self.follow_mode = fm
        elif not why:
            why = f'follow_mode must be hold, sweep_y (old name sweep) or sweep_x: {fm}'
        draw = None
        if not why and self.drone_mode != 'none':
            try:
                draw = self.draw_drone(k)
            except ValueError as e:
                why = str(e)
        if why:
            res.success = False
            res.message = json.dumps({'error': why + ' - nothing changed, try again'})
            self.get_logger().warn(f'/sim/reset refused: {why}')
            return res
        self.busy = True
        t0, w0 = self.now(), time.time()
        phases, t = {}, t0
        try:
            was_stopped = self.protective_stop     # read before the hold: the hold releases the protective stop
            self._hold(True)
            if self.drone_motion == 'follow' or self.tag_observe:
                self._follow_cmd({'mode': 'off'})     # tag follow stops (and forgets the boat) before the drone goes
            # 2. remove the drone (and anchor). Detach FIRST and wait until Gazebo has done it: removing the
            #    drone while its DetachableJoint still holds it crashed Gazebo (DART WeldJointConstraint on a
            #    deleted body, segfault).
            if self.drone_mode == 'px4' and (self.px4_state or {}).get('armed'):
                self._px4_call('kill')         # motors off first (Isaac Sim: kill -> teleport -> PX4 restart)
                if not self.wait_sim(2.0, until=lambda: not (self.px4_state or {}).get('armed')):
                    raise RuntimeError('PX4 still armed 2 s after kill')
            if self.drone_mode != 'none' and self.attached is not False:
                self.pub_detach.publish(Empty())
                if not self.wait_sim(2.0, until=lambda: self.attached is False):
                    raise RuntimeError('drone did not report "detached" within 2 s')
            if self.drone_mode != 'none':
                self.wait_sim(0.05)
                self._delete('drone')
                self.wait_sim(0.05)
                self._delete('drone_anchor')
                self.wait_sim(0.05)
                self.attached = None
                phases['remove_drone'], t = self.now() - t, self.now()
            # 3. arm to the start pose, gripper open
            if was_stopped:
                self._move_joints(self.pub_arm, self.arm_joints, self.escape_pose, self.reset_arm_time)
                self.wait_sim(self.reset_arm_time + 0.3)
            self._move_joints(self.pub_arm, self.arm_joints, self.init_pose, self.reset_arm_time)
            self._move_joints(self.pub_grip, [self.gripper_joint], [self.gripper_open], self.reset_arm_time)
            self.wait_sim(self.reset_arm_time + 0.3)
            off = {j: round(self.q_arm[j] - q, 4) for j, q in zip(self.arm_joints, self.init_pose)
                   if j in self.q_arm and abs(self.q_arm[j] - q) > self.reset_arrive_tol}
            if off or not self.q_arm:
                raise RuntimeError(f'arm did not reach init_pose (rad off: {off or "no /joint_states"})')
            phases['arm_to_start'], t = self.now() - t, self.now()
            # 4. new hover position, 5. spawn
            px4 = None
            if self.drone_mode == 'none':
                name = target = offset = pos_base = pos = yaw = attached = spawn = None
                base, _ = self.mean_base()
            else:
                name, target, offset, pos_base = draw['name'], draw['target'], draw['jitter'], draw['body']
                pos, yaw, base, spawn = self.place_drone(pos_base, draw['dyaw'])
                attached = self.wait_sim(2.0, until=lambda: self.attached is True)
                phases['spawn_drone'], t = self.now() - t, self.now()
            if self.drone_mode == 'px4':
                # hover sine seed: reset seed + 1,000,000 (Isaac Sim sim_reset)
                px4 = self._px4_start(spawn, self.seed + k + 1_000_000, phases, pos_base, yaw, draw['dyaw'],
                                      hover_z=pos[2])
                t = self.now()
            # 6. commands again
            self._hold(False)
            self.reset_count += 1
            self._odom_origin()           # episode start = odom origin
            r5 = (lambda v: None if v is None else [round(a, 5) for a in v])
            info = {'reset_count': self.reset_count, 'seed': self.seed, 'draw_index': k, 'offset_seed': self.seed + k,
                    'hover_preset': self.hover_preset if self.drone_motion == 'hover' else None,
                    'drone_group': draw and draw['group'], 'drone_target': name, 'drone_target_base': target,
                    'drone_offset': r5(offset), 'drone_grasp_base': r5(draw and draw['grasp']),
                    'drone_pos_base': r5(pos_base),
                    'drone_yaw_offset_deg': None if draw is None else round(math.degrees(draw['dyaw']), 3),
                    'drone_labels': draw and draw['labels'], 'drone_motion': draw and draw['motion'],
                    'drone_world': r5(pos), 'drone_yaw': None if yaw is None else round(yaw, 5),
                    'drone_spawn_world': r5(spawn),
                    'mean_robot_base': [round(v, 5) for v in base],
                    'init_pose': self.init_pose, 'drone_attached': attached,
                    'phases': {k2: round(v, 3) for k2, v in phases.items()},
                    'drone_mode': self.drone_mode, 'px4': px4,
                    'sim_time': round(self.now(), 4), 'sim_s': round(self.now() - t0, 3), 'wall_s': round(time.time() - w0, 3)}
            res.success = True
            res.message = json.dumps(info)
            self.get_logger().info(f'reset {self.reset_count}: '
                                   + ('no drone' if name is None else
                                      f'drone {name}' + (f' (group {draw["group"]})' if draw['group'] else '')
                                      + f' grasp point {info["drone_grasp_base"]} yaw {info["drone_yaw_offset_deg"]} deg'
                                      + f' -> body {info["drone_pos_base"]}, labels {info["drone_labels"]}')
                                   + self._approach_text(px4)
                                   + f', {info["sim_s"]} s sim')
        except Exception as e:  # noqa: BLE001  report, keep the hold on (no commands until a reset succeeds)
            res.success = False
            res.message = json.dumps({'error': str(e), 'phases': phases})
            self.get_logger().error(f'reset failed: {e}')
        finally:
            self.busy = False
        return res

    def _on_kill(self, req, res):
        t = self.get_clock().now().nanoseconds * 1e-9
        if self.drone_mode == 'none':
            res.success = False
            res.message = json.dumps({'sim_time': t, 'error': 'no drone (drone_mode none)'})
            return res
        if self.drone_mode == 'px4':
            try:
                info = self._px4_call('kill', timeout=10.0)
                res.success = True
                res.message = json.dumps({'sim_time': t, 'px4': 'kill', 'hover_freeze': (info or {}).get('reference', {})
                                          .get('freeze') if isinstance(info, dict) else None})
                self.get_logger().info(f'drone motors off (PX4 kill) at sim time {t:.3f} s')
            except Exception as e:  # noqa: BLE001
                res.success = False
                res.message = json.dumps({'sim_time': t, 'error': str(e)})
            return res
        if not self.spawned or self.attached is False:
            res.success = False
            res.message = json.dumps({'sim_time': t, 'error': 'drone is not held (not spawned or already off)'})
            return res
        self.pub_detach.publish(Empty())
        self.wait_sim(1.0, until=lambda: self.attached is False)
        res.success = True
        res.message = json.dumps({'sim_time': t})
        self.get_logger().info(f'drone motors off at sim time {t:.3f} s')
        return res


def main():
    rclpy.init()
    node = SceneNode()
    ex = MultiThreadedExecutor()
    ex.add_node(node)
    try:
        ex.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except Exception:  # noqa: BLE001  the executor may fail on a context that the shutdown signal already closed
        if rclpy.ok():
            raise
    node.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()


if __name__ == '__main__':
    main()
