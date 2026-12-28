"""ROS 2 node: a drone_grasp_rl v2 policy grasps the drone in the Gazebo ocean scene (docs/rl_policy.md).

Needs the scene launched with the true state and the 120 Hz command stream:

  ros2 launch ocean_sim2sim_bringup wamv_arm.launch.py drone_mode:=fixed ground_truth:=true arm_command:=stream
  ros2 run ocean_sim2sim_rl rl_policy_node --ros-args -p checkpoint:=<run>/model_<n>.pt -p base_level:=L2

Clock: the 120 Hz physics ticks of the policy loop are the /joint_state_broadcaster/joint_states messages (240 Hz,
every Gazebo physics step) whose stamp is a multiple of 1/120 s; each tick waits for the boat and drone ground truth
of the same stamp. On a tick (Isaac ManagerBasedRLEnv.step order, ocean_sim2sim_rl.agent):

  every 4th tick: judge + terminations on the state now -> actor input -> actor -> TCP target, IK, gripper latch
  every tick:     joint ramp + stabilization -> /joint_command = q_cmd + lead_time * qd_cmd

lead_time: the Gazebo joints follow a position command with a first-order lag (gz_ros2_control position interface,
proportional gain 0.15 per 240 Hz step: 27.8 ms), where Isaac's drives get the position and the velocity target; the
lead gives the same tracking at constant velocity.

Topics in:  /robot_description, /joint_state_broadcaster/joint_states, /sim/boat_ground_truth,
            /sim/drone_ground_truth, /sim/robot_contacts (drone contact forces), /protective_stop
Topics out: /joint_command, /gripper/command, /rl/status (JSON per policy step), /rl/episode (JSON per episode)
Services:   /rl/start (std_srvs/Trigger): start an episode at the next tick (after /sim/reset of the scene);
            /rl/stop: end it. The drone is switched off by /sim/drone_kill when the judge confirms the grasp.
"""
import json
import math
import os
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

from ocean_sim2sim_interface.kinematics import Chain

from . import rot
from .agent import BASE_LEVELS, DRONE_SOURCES, Agent
from .control import kinematics
from .episode import PHASE_NAMES, RobotBodies, State
from .offline_scenario import scripted_action
from .policy import Checkpoint

NS = 1_000_000_000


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
        if self.test_action not in ('', 'zero', 'scripted'):
            raise RuntimeError(f'test_action must be empty, zero or scripted: {self.test_action}')
        if not ck_path:
            raise RuntimeError('parameter checkpoint (path of <run>/model_<n>.pt) is required')
        why = self._check_inputs(self.base_level, self.drone_source)
        if why:
            raise RuntimeError(why)
        self.ck = Checkpoint(ck_path)
        self.get_logger().info(self.ck.summary())
        self.arm_cfg = self.ck.action_cfg('arm_action')
        self.joints = list(self.arm_cfg['joint_names'])
        self.tick_ns = int(round(self.ck.physics_dt * NS))
        self.decimation = int(round(self.ck.step_dt / self.ck.physics_dt))

        self.agent = None
        self.urdf = None
        self.boat_gt = deque(maxlen=480)
        self.drone_gt = deque(maxlen=480)
        self.contacts = deque(maxlen=480)
        self.pending = deque()
        self.base_hist = deque(maxlen=int(60.0 / self.ck.physics_dt))   # (ns, link0 pos, yaw) per tick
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
        self.cmd_pub = self.create_publisher(JointState, '/joint_command', 100)
        self.grip_pub = self.create_publisher(Float64, '/gripper/command', 10)
        self.status_pub = self.create_publisher(String, '/rl/status', 100)
        self.episode_pub = self.create_publisher(String, '/rl/episode', latched)
        self.create_service(Trigger, '/rl/start', self._on_start)
        self.create_service(Trigger, '/rl/stop', self._on_stop)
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
        if source == 'aruco':
            return 'drone_source aruco: not implemented yet (step 3 of docs/rl_policy.md)'
        return None

    # -- inputs ------------------------------------------------------------------------------------------------
    def _on_description(self, msg):
        if self.agent is not None:
            return
        self.urdf = msg.data
        self.agent = Agent(self.ck, self.urdf, self.base_level, self.drone_source, self.seed)
        self.bodies = RobotBodies(lambda u, b, t, j: kinematics(u, b, t, j), self.urdf, self.joints,
                                  self.arm_cfg['base_link'])
        T = Chain(self.urdf, self.boat_link, self.arm_cfg['base_link']).fk([])
        self.T_boat_base = T
        self.lower = self.agent.arm.kin.lower.numpy()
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
        self.base_hist.append((ns, base_pos, base[4]))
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
        base_in_rest = ep['rest'].relative(base_pos, base_quat)
        k = round((ns - ep['ns0']) / self.tick_ns)
        while ep['k_next'] < k:                      # missed ticks: ramp only
            ag.physics_tick(base_in_rest)
            ep['k_next'] += 1
            ep['missed'] += 1
        if k < ep['k_next']:
            return                                   # an old tick (out of order)
        if k // self.decimation > ep['policy_steps']:
            ep['policy_steps'] = k // self.decimation
            s = self._state(ns, js, base, drone)
            s.drone_reference = ep['drone_ref']
            done, reasons = ag.judge_step(s)
            if ag.kill_drone and self.kill_drone and not ep['killed']:
                ep['killed'] = True
                ep['t_kill'] = s.time
                if self.kill_cli.service_is_ready():
                    self.kill_cli.call_async(Trigger.Request())
            self._record(ep, s, after_judge=True)
            if done:
                self._end(reasons)
                return
            ag.observe(s, base_in_rest)
            self._act(ep, s)
        q_cmd, qd_cmd = ag.physics_tick(base_in_rest)
        self._send(q_cmd, qd_cmd)
        ep['k_next'] = k + 1
        ep['ticks'] += 1
        self._timing(w0)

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
        base_in_rest = rest.relative(base_pos, base_quat)
        past = None
        if ag.base.l2_imu:
            n, stride = ag.base.history_length, self.decimation
            rows = list(self.base_hist)[::-1][::stride][:n][::-1]       # one per policy step, ending now
            if rows:
                vals = []
                for _, p, y in rows:
                    t = rest.R.T @ (p - rest.pos)
                    vals.append((t[2], math.atan2(math.sin(y - rest.yaw), math.cos(y - rest.yaw))))
                past = torch.tensor(vals, dtype=torch.float32).T
        seed = self.episode_seed if self.episode_seed >= 0 else self.seed + 1000 * self.episodes_done
        ag.reset(s.q, s.gripper_angle, base_in_rest, past, seed=seed)
        drone_b = rot.quat_apply_inverse(s.base_quat, s.drone_pos - s.base_pos)[0]
        self.episode = ep = {
            'index': self.episodes_done, 'seed': seed, 't0': s.time, 'ns0': ns, 'k_next': 0, 'policy_steps': 0,
            'missed': 0, 'tick_ms': [], 'ticks': 0, 'rest': rest, 'killed': False,
            't_kill': None, 'drone_ref': s.drone_pos.clone(), 'log': [], 'gripper_cmd': None,
            'drone_start_base': [round(float(v), 4) for v in drone_b],
            'history_s': round(len(past[0]) * self.ck.step_dt, 1) if past is not None else None,
            'max_track_err': 0.0, 'min_dist': math.inf, 'wall0': time.time()}
        s.drone_reference = ep['drone_ref']
        ag.observe(s, base_in_rest)
        self._act(ep, s)
        q_cmd, qd_cmd = ag.physics_tick(base_in_rest)
        self._send(q_cmd, qd_cmd)
        ep['k_next'], ep['ticks'] = 1, 1
        self.get_logger().info(
            f'episode {ep["index"]} start (seed {seed}): drone body in base {ep["drone_start_base"]}, rest frame from '
            f'{rest.samples} ticks, L2 history {ep["history_s"]} s')

    def _act(self, ep, s):
        s.drone_reference = ep['drone_ref']
        action = None
        if self.test_action == 'zero':
            action = torch.tensor([[0.0, 0.0, 0.0, 2.0]])
        elif self.test_action == 'scripted':
            action = scripted_action(vars(s))
        a, g = self.agent.act(s, action)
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
                          'base_pos': s.base_pos[0].tolist(), 'base_quat': s.base_quat[0].tolist()})

    def _end(self, reasons):
        ep, ag = self.episode, self.agent
        self.episode = None
        self.episodes_done += 1
        res = {'episode': ep['index'], 'seed': ep['seed'], 'checkpoint': f'{self.ck.run_name}/{self.ck.path.name}',
               'base_level': self.base_level, 'drone_source': self.drone_source, 'test_action': self.test_action,
               'reasons': reasons,
               'success': reasons == ['success'], 'steps': ag.step_count,
               'duration_s': round(ag.step_count * self.ck.step_dt, 3), 'judge': ag.judge.summary(),
               'drone_start_base': ep['drone_start_base'], 'min_dist': round(ep['min_dist'], 4),
               'max_track_err_deg': round(math.degrees(ep['max_track_err']), 3), 'killed': ep['killed'],
               'ticks': ep['ticks'], 'missed_ticks': ep['missed'],
               'tick_ms': {'mean': round(float(np.mean(ep['tick_ms'])), 2) if ep['tick_ms'] else None,
                           'p99': round(float(np.percentile(ep['tick_ms'], 99)), 2) if ep['tick_ms'] else None,
                           'max': round(float(np.max(ep['tick_ms'])), 2) if ep['tick_ms'] else None},
               'wall_s': round(time.time() - ep['wall0'], 2), 'stats': dict(self.stats)}
        self.episode_pub.publish(String(data=json.dumps(res)))
        self.get_logger().info(f'episode {ep["index"]} end: {reasons} after {res["duration_s"]} s, judge '
                               f'{res["judge"]["phase"]}, min dist {res["min_dist"]} m, max tracking error '
                               f'{res["max_track_err_deg"]} deg, missed ticks {ep["missed"]}, tick {res["tick_ms"]} ms')
        if self.log_dir:
            d = Path(os.path.expanduser(self.log_dir))
            d.mkdir(parents=True, exist_ok=True)
            with open(d / 'episodes.jsonl', 'a') as f:
                f.write(json.dumps(res) + '\n')
            rest = ep['rest']
            torch.save({'result': res, 'log': ep['log'], 'terms': self.agent.term_names,
                        'rest': {'pos': rest.pos.tolist(), 'yaw': rest.yaw}},   # base truth in the rest frame
                       d / f'episode_{ep["index"]:04d}_{self.base_level}_{self.drone_source}_seed{ep["seed"]}.pt')

    # -- services ----------------------------------------------------------------------------------------------
    def _on_start(self, req, res):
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
        level = str(self.get_parameter('base_level').value)
        source = str(self.get_parameter('drone_source').value)
        why = why or self._check_inputs(level, source)
        if why:
            res.success, res.message = False, why
            return res
        if (level, source) != (self.base_level, self.drone_source):
            self.agent = Agent(self.ck, self.urdf, level, source, self.seed)
            self.base_level, self.drone_source = level, source
            self.get_logger().info(f'inputs changed: base {level}, drone {source}')
        self.episode_seed = int(self.get_parameter('episode_seed').value)
        self.start_req = True
        res.success, res.message = True, f'starting at the next tick (base {level}, drone {source})'
        return res

    def _on_stop(self, req, res):
        res.success = self.episode is not None
        self.stop_req = res.success
        res.message = 'stopping' if res.success else 'no episode running'
        return res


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
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
