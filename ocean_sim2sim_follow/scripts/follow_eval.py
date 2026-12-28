#!/usr/bin/env python3
"""Wind / waves / tag follow evaluation runs (docs/tag_follow.md): one condition per call.

  follow_eval.py run NAME [--arm ur5|rb10] [--drone iris|spry_plus|spry_plus_aruco] [--world ...] [--wave-gain G] [--wave-direction-deg D] [--wind-speed S]
                 [--wind-direction-deg D] [--wind-gust G] [--no-drone-wind] [--drone-mode px4|none]
                 [--drone-motion static|follow]
                 [--follow-mode hold|sweep_y|sweep_x] [--drone-camera] [--episodes N] [--duration S] [--pos-base X Y Z] [--retry]
  follow_eval.py table DIR [DIR ...]     summary table of finished runs

run: starts the bringup headless (props still, no aux views) with the condition, waits for the scene, sets the drone
  hover point (scene use_drone_targets false, drone_offset 0, drone_yaw_deg 0, drone_pos_base = --pos-base = the drone
  grasp point (docs/drone_positions.md), default the centre of the training box (0.55, 0, 0.75)), then per episode: /sim/reset (the scene flies the drone to the
  point, approach included) -> record --duration s sim -> metrics. Stops the bringup.
  --retry (static drone only): when the drone leaves the reach box (xy, robot base frame) the hover point is moved back
  to the box point of the boat now (/drone/px4/target), as an operator would re-place the drone; counted as a retry.
Recorded (ground truth = evaluation only): /sim/boat_odometry (boat pose, 50 Hz), /drone/odometry (drone pose, 60 Hz),
  /drone/px4/state (target, follow, wind; 10 Hz), /vrx/debug/wind/speed, /drone/follow/status (per camera frame),
  /clock. Robot base and tag ground truth from robot_description (fixed chains, as the scene).
Metrics per episode (metrics.json, episodes.jsonl, ep<k>.npz, ep<k>.png):
  boat     drift velocity (linear fit of the boat position over the episode) [cm/s], direction [deg], yaw rate [deg/s]
  wind     speed mean / std (topic)
  drone    tilt (body z from vertical) mean / max [deg], world error |p - PX4 target| mean / RMS / max, knocked
           (error > 0.10 m at any time: drone_grasp_rl drone_knocked) and the share of time above it, speed /
           acceleration max
  relative drone in the level robot base frame minus the hover point (sweep: minus the sweep point): xy mean / RMS / max,
           in the reach box (Isaac drone_targets_base x 0.45..0.65, y -0.2..0.2; z 0.70..0.80 separately) [% of time],
           first exit [s], retries
  tag      detection ratio [% of camera frames], longest gap, measured tag error vs ground truth (xy, heading), filter
           error, frame -> setpoint latency (sim), processing time (wall), follow states [% of time]
"""
import argparse
import json
import math
import os
import re
import signal
import subprocess
import sys
import threading
import time
from datetime import datetime

import numpy as np
import rclpy
from geometry_msgs.msg import PointStamped
from nav_msgs.msg import Odometry
from rcl_interfaces.msg import Parameter as ParamMsg, ParameterType, ParameterValue
from rcl_interfaces.srv import SetParameters
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rosgraph_msgs.msg import Clock
from std_msgs.msg import Float32, String
from std_srvs.srv import Trigger

from ocean_sim2sim_interface.scene_node import fixed_chain
from ocean_sim2sim_recording.proc import gazebo_servers, kill_group, read_argv, sim_processes, sweep

REACH = {'x': (0.45, 0.65), 'y': (-0.20, 0.20), 'z': (0.70, 0.80)}   # Isaac Sim drone_targets_base region [m]
KNOCKED = 0.10                                                     # [m] drone_grasp_rl drone_knocked max_distance
ANSI = re.compile(r'\x1b\[[0-9;]*m')


def quat_R(x, y, z, w):
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def wrap(a):
    return (np.asarray(a) + np.pi) % (2 * np.pi) - np.pi


def stamp(h):
    return h.stamp.sec + h.stamp.nanosec * 1e-9


# ====================================================================================================== recorder node
class Recorder(Node):
    def __init__(self):
        super().__init__('follow_eval')
        self.lock = threading.Lock()
        self.on = False
        self.clear()
        self.urdf = None
        self.sim_t = None
        self.boat_last = self.drone_last = None
        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(String, '/robot_description', lambda m: setattr(self, 'urdf', m.data), latched)
        self.create_subscription(Clock, '/clock', self._on_clock, 10)
        self.create_subscription(Odometry, '/sim/boat_odometry', self._on_boat, 50)
        self.create_subscription(Odometry, '/drone/odometry', self._on_drone, 50)
        self.create_subscription(String, '/drone/px4/state', self._on_state, 20)
        self.create_subscription(Float32, '/vrx/debug/wind/speed', self._on_wind, 50)
        self.create_subscription(String, '/drone/follow/status', self._on_status, 100)
        self.reset_cli = self.create_client(Trigger, '/sim/reset')
        self.param_cli = self.create_client(SetParameters, '/ocean_sim2sim_scene/set_parameters')
        self.pub_target = self.create_publisher(PointStamped, '/drone/px4/target', 10)

    def clear(self):
        self.d = {'boat': [], 'drone': [], 'state': [], 'wind': [], 'status': [], 'clock': []}

    def _rec(self, key, row):
        if self.on:
            with self.lock:
                self.d[key].append(row)

    def _on_clock(self, m):
        self.sim_t = m.clock.sec + m.clock.nanosec * 1e-9
        self._rec('clock', (time.time(), self.sim_t))

    def _on_boat(self, m):
        p, q = m.pose.pose.position, m.pose.pose.orientation
        row = (stamp(m.header), p.x, p.y, p.z, q.x, q.y, q.z, q.w)
        self.boat_last = row
        self._rec('boat', row)

    def _on_drone(self, m):
        p, q = m.pose.pose.position, m.pose.pose.orientation
        row = (stamp(m.header), p.x, p.y, p.z, q.x, q.y, q.z, q.w)
        self.drone_last = row
        self._rec('drone', row)

    def _on_state(self, m):
        self._rec('state', json.loads(m.data))

    def _on_wind(self, m):
        if self.sim_t is not None:
            self._rec('wind', (self.sim_t, float(m.data)))

    def _on_status(self, m):
        self._rec('status', json.loads(m.data))

    def take(self):
        with self.lock:
            d, self.d = self.d, None
        self.clear()
        return d

    def call(self, cli, req, timeout):
        if not cli.wait_for_service(timeout_sec=min(timeout, 30.0)):
            raise RuntimeError(f'service {cli.srv_name} not available')
        fut = cli.call_async(req)
        t0 = time.time()
        while not fut.done():
            if time.time() - t0 > timeout:
                raise RuntimeError(f'service {cli.srv_name}: no answer in {timeout:g} s')
            time.sleep(0.02)
        return fut.result()

    def set_scene(self, pos_base):
        req = SetParameters.Request()
        req.parameters = [
            ParamMsg(name='use_drone_targets', value=ParameterValue(type=ParameterType.PARAMETER_BOOL, bool_value=False)),
            ParamMsg(name='drone_offset', value=ParameterValue(type=ParameterType.PARAMETER_DOUBLE, double_value=0.0)),
            ParamMsg(name='drone_pos_base', value=ParameterValue(type=ParameterType.PARAMETER_DOUBLE_ARRAY,
                                                                 double_array_value=[float(v) for v in pos_base])),
            # drone heading = the base heading (RB10 default: random +-90 deg for static / hover)
            ParamMsg(name='drone_yaw_deg', value=ParameterValue(type=ParameterType.PARAMETER_DOUBLE_ARRAY,
                                                                double_array_value=[0.0]))]
        res = self.call(self.param_cli, req, 10.0)
        if not all(r.successful for r in res.results):
            raise RuntimeError(f'scene parameters not set: {res.results}')


# ====================================================================================================== geometry
BASE_LINK = {'ur5': 'robot_mount', 'rb10': 'link0'}     # robot base of each arm preset (interface robot_base_link)


class Frames:
    """Fixed chains from robot_description: boat -> robot base, boat -> tag plate."""

    def __init__(self, urdf, boat_link='wamv/base_link', base_link='robot_mount', tag_link='apriltag_frame'):
        self.R_bb, self.t_bb = (np.array(a, dtype=float) for a in fixed_chain(urdf, boat_link, base_link))
        try:
            self.R_bt, self.t_bt = (np.array(a, dtype=float) for a in fixed_chain(urdf, boat_link, tag_link))
        except RuntimeError:
            self.R_bt = self.t_bt = None

    def base(self, boat):
        """boat rows (t, p, q) -> robot base position (N, 3) and heading (N,)."""
        p, out_p, out_y = boat[:, 1:4], [], []
        for row in boat:
            R = quat_R(*row[4:8])
            out_p.append(row[1:4] + R @ self.t_bb)
            Rb = R @ self.R_bb
            out_y.append(math.atan2(Rb[1, 0], Rb[0, 0]))
        return np.array(out_p) if len(out_p) else p, np.array(out_y)

    def tag(self, boat):
        out_p, out_y = [], []
        for row in boat:
            R = quat_R(*row[4:8])
            out_p.append(row[1:4] + R @ self.t_bt)
            Rt = R @ self.R_bt
            out_y.append(math.atan2(Rt[1, 0], Rt[0, 0]))
        return np.array(out_p), np.array(out_y)


def interp(t_src, v_src, t):
    v_src = np.asarray(v_src, dtype=float)
    if v_src.ndim == 1:
        return np.interp(t, t_src, v_src)
    return np.stack([np.interp(t, t_src, v_src[:, k]) for k in range(v_src.shape[1])], axis=1)


def interp_angle(t_src, a_src, t):
    return wrap(np.interp(t, t_src, np.unwrap(a_src)))


def to_base(p_world, base_p, base_yaw):
    d = p_world - base_p
    c, s = np.cos(base_yaw), np.sin(base_yaw)
    return np.stack([c * d[:, 0] + s * d[:, 1], -s * d[:, 0] + c * d[:, 1], d[:, 2]], axis=1)


def stats(a, scale=1.0, nd=2):
    a = np.asarray(a, dtype=float)
    if a.size == 0:
        return None
    return {'mean': round(float(np.mean(a)) * scale, nd), 'rms': round(float(np.sqrt(np.mean(a * a))) * scale, nd),
            'max': round(float(np.max(np.abs(a))) * scale, nd)}


def longest_true(mask, dt):
    best = cur = 0
    for m in mask:
        cur = cur + 1 if m else 0
        best = max(best, cur)
    return best * dt


# ====================================================================================================== metrics
def metrics(d, fr, ctx, ep_info):
    out = {}
    boat = np.array(d['boat'], dtype=float)
    t0, t1 = ctx['t0'], ctx['t1']
    boat = boat[(boat[:, 0] >= t0) & (boat[:, 0] <= t1)]
    out['sim_s'] = round(t1 - t0, 2)
    clk = np.array(d['clock'], dtype=float)
    if len(clk) > 2:
        out['rtf'] = round(float((clk[-1, 1] - clk[0, 1]) / max(1e-6, clk[-1, 0] - clk[0, 0])), 3)
    # boat
    tb = boat[:, 0]
    bp, byaw = fr.base(boat)
    A = np.stack([tb - tb[0], np.ones_like(tb)], axis=1)
    vx, vy = (np.linalg.lstsq(A, boat[:, k], rcond=None)[0][0] for k in (1, 2))
    yaw_boat = np.array([math.atan2(*(lambda R: (R[1, 0], R[0, 0]))(quat_R(*r[4:8]))) for r in boat])
    r = np.linalg.lstsq(A, np.unwrap(yaw_boat), rcond=None)[0][0]
    out['boat'] = {'drift_cm_s': round(math.hypot(vx, vy) * 100, 2), 'drift_vx_vy_cm_s': [round(vx * 100, 2), round(vy * 100, 2)],
                   'drift_dir_deg': round(math.degrees(math.atan2(vy, vx)), 1),
                   'yaw_rate_deg_s': round(math.degrees(r), 3),
                   'yaw_change_deg': round(math.degrees(np.unwrap(yaw_boat)[-1] - np.unwrap(yaw_boat)[0]), 2),
                   'moved_m': round(float(np.linalg.norm(boat[-1, 1:3] - boat[0, 1:3])), 3)}
    w = np.array(d['wind'], dtype=float)
    if len(w):
        w = w[(w[:, 0] >= t0) & (w[:, 0] <= t1)]
        out['wind'] = {'speed_mean': round(float(w[:, 1].mean()), 3), 'speed_std': round(float(w[:, 1].std()), 3),
                       'samples': int(len(w))}
    if not d['drone']:
        return out, {'t': tb, 'boat_xy': boat[:, 1:3]}
    # drone
    dr = np.array(d['drone'], dtype=float)
    dr = dr[(dr[:, 0] >= t0) & (dr[:, 0] <= t1)]
    td = dr[:, 0]
    pd = dr[:, 1:4]
    tilt = np.array([math.degrees(math.acos(max(-1.0, min(1.0, quat_R(*q)[2, 2])))) for q in dr[:, 4:8]])
    dyaw_d = np.array([math.atan2(quat_R(*q)[1, 0], quat_R(*q)[0, 0]) for q in dr[:, 4:8]])
    vel = np.gradient(pd, td, axis=0)
    acc = np.gradient(vel, td, axis=0)
    k = max(1, int(round(0.2 / np.median(np.diff(td)))))       # 0.2 s smoothing for speed / acceleration
    ker = np.ones(k) / k
    sm = lambda a: np.stack([np.convolve(a[:, j], ker, mode='same') for j in range(a.shape[1])], axis=1)  # noqa: E731
    st = [s for s in d['state'] if s.get('t') is not None and t0 <= s['t'] <= t1 and s.get('target') is not None]
    err_w = None
    if st:
        ts = np.array([s['t'] for s in st])
        tg = np.array([s['target'] for s in st])
        err_w = np.linalg.norm(pd - interp(ts, tg, td), axis=1)
    bpd, byd = interp(tb, bp, td), interp_angle(tb, byaw, td)
    rel = to_base(pd, bpd, byd)
    want = np.tile(np.asarray(ctx['pos_base'], dtype=float), (len(td), 1))
    sweep = ctx.get('sweep')
    if sweep:                                    # sweep point in the base frame (axis in the tag frame = base frame here)
        s_path = sweep['speed'] * np.clip(td - ctx['t_follow'], 0, None)
        A_ = sweep['amplitude']
        u = (s_path + A_) % (4 * A_)
        tri = np.where(u < 2 * A_, u - A_, 3 * A_ - u)
        want[:, :2] += tri[:, None] * np.asarray(sweep['axis'])[None, :]
    drel = rel - want
    in_xy = ((rel[:, 0] >= REACH['x'][0]) & (rel[:, 0] <= REACH['x'][1]) & (rel[:, 1] >= REACH['y'][0])
             & (rel[:, 1] <= REACH['y'][1]))
    in_z = (rel[:, 2] >= REACH['z'][0]) & (rel[:, 2] <= REACH['z'][1])
    exit_i = np.flatnonzero(~in_xy)
    out['drone'] = {
        'tilt_deg': {'mean': round(float(tilt.mean()), 2), 'max': round(float(tilt.max()), 2)},
        'world_error_m': None if err_w is None else stats(err_w, 1.0, 4),
        'knocked': None if err_w is None else bool((err_w > KNOCKED).any()),
        'knocked_time_pct': None if err_w is None else round(100.0 * float((err_w > KNOCKED).mean()), 1),
        'speed_max_m_s': round(float(np.linalg.norm(sm(vel), axis=1).max()), 3),
        'accel_max_m_s2': round(float(np.linalg.norm(sm(acc), axis=1).max()), 3),
        'yaw_vs_base_deg': stats(np.degrees(wrap(dyaw_d - byd)), 1.0, 2)}
    out['relative'] = {
        'xy_error_m': stats(np.linalg.norm(drel[:, :2], axis=1), 1.0, 4),
        'x_error_m': stats(drel[:, 0], 1.0, 4), 'y_error_m': stats(drel[:, 1], 1.0, 4),
        'z_m': {'min': round(float(rel[:, 2].min()), 4), 'max': round(float(rel[:, 2].max()), 4)},
        'in_reach_xy_pct': round(100.0 * float(in_xy.mean()), 1), 'in_reach_z_pct': round(100.0 * float(in_z.mean()), 1),
        'in_reach_xyz_pct': round(100.0 * float((in_xy & in_z).mean()), 1),
        'first_exit_s': None if not len(exit_i) else round(float(td[exit_i[0]] - t0), 2),
        'retries': ctx.get('retries', 0), 'retry_times_s': ctx.get('retry_times', [])}
    # tag
    stt = [s for s in d['status'] if t0 <= s['t'] <= t1]
    series = {'t': td, 'rel': rel, 'want': want, 'boat_xy': boat[:, 1:3], 'tb': tb, 'tilt': tilt}
    if stt and fr.R_bt is not None:
        tt = np.array([s['t'] for s in stt])
        det = np.array([bool(s['det']) for s in stt])
        dt_f = float(np.median(np.diff(tt))) if len(tt) > 1 else 1 / 30.0
        tp, ty = fr.tag(boat)
        tag = {'frames': int(len(stt)), 'detected_pct': round(100.0 * float(det.mean()), 1),
               'longest_gap_s': round(longest_true(~det, dt_f), 3),
               'proc_ms': stats([s['proc_ms'] for s in stt], 1.0, 2)}
        dets = [s for s in stt if s['det']]
        if dets:
            tm = np.array([s['t'] for s in dets])
            meas = np.array([s['tag'] for s in dets])
            truth_p, truth_y = interp(tb, tp, tm), interp_angle(tb, ty, tm)
            e = meas[:, :2] - truth_p[:, :2]
            tag['measured_xy_error_m'] = stats(np.linalg.norm(e, axis=1), 1.0, 4)
            tag['measured_xy_bias_m'] = [round(float(v), 4) for v in e.mean(axis=0)]
            tag['measured_xy_noise_std_m'] = [round(float(v), 4) for v in e.std(axis=0)]
            tag['measured_z_error_m'] = stats(meas[:, 2] - truth_p[:, 2], 1.0, 4)
            tag['measured_heading_error_deg'] = stats(np.degrees(wrap(meas[:, 3] - truth_y)), 1.0, 3)
            tag['distance_m'] = stats([s['dist'] for s in dets], 1.0, 3)
            tag['side_px'] = stats([s['side_px'] for s in dets], 1.0, 1)
            tag['margin'] = stats([s['margin'] for s in dets], 1.0, 1)
            series.update(tm=tm, meas=meas, truth=truth_p)
        kfs = [s for s in stt if s.get('kf') is not None and s.get('kf_t') is not None]
        if kfs:
            tk = np.array([s['kf_t'] for s in kfs])
            kx = np.array([s['kf'] for s in kfs])
            tpk = interp(tb, tp, tk)
            tag['filter_xy_error_m'] = stats(np.linalg.norm(kx[:, :2] - tpk[:, :2], axis=1), 1.0, 4)
            vt = interp(tb, np.gradient(tp, tb, axis=0), tk)
            tag['filter_velocity_error_cm_s'] = stats(np.linalg.norm(kx[:, 3:5] - vt[:, :2], axis=1), 100.0, 2)
        sps = [s for s in stt if s.get('sp')]
        if sps:
            tag['frame_to_setpoint_s'] = stats([s['now'] - s['t'] for s in sps], 1.0, 4)
            states = [s['sp']['state'] for s in sps]
            tag['follow_states_pct'] = {k: round(100.0 * states.count(k) / len(states), 1) for k in sorted(set(states))}
        series['det_t'], series['det'] = tt, det
        out['tag'] = tag
    fs = [s.get('follow') for s in st if s.get('follow')]
    if fs:
        out['follow_bridge'] = {'timeouts': fs[-1].get('timeouts'), 'setpoints': fs[-1].get('setpoints')}
    return out, series


def plot(series, path, title):
    try:
        import matplotlib
        matplotlib.use('Agg')
        import matplotlib.pyplot as plt
    except ImportError:
        return
    fig, ax = plt.subplots(1, 3, figsize=(16, 4.8))
    if 'rel' in series:
        rel, want = series['rel'], series['want']
        ax[0].add_patch(plt.Rectangle((REACH['y'][0], REACH['x'][0]), REACH['y'][1] - REACH['y'][0],
                                      REACH['x'][1] - REACH['x'][0], fill=False, ls='--', color='gray', label='reach box'))
        ax[0].plot(rel[:, 1], rel[:, 0], lw=0.8, label='drone')
        ax[0].plot(want[:, 1], want[:, 0], 'k:', lw=0.8, label='hover point')
        ax[0].set_xlabel('base y [m]')
        ax[0].set_ylabel('base x [m]')
        ax[0].invert_xaxis()
        ax[0].axis('equal')
        ax[0].legend(fontsize=8)
        ax[0].set_title('drone in the robot base frame')
        t = series['t'] - series['t'][0]
        ax[1].plot(t, (rel - want)[:, 0] * 100, lw=0.8, label='x')
        ax[1].plot(t, (rel - want)[:, 1] * 100, lw=0.8, label='y')
        if 'det' in series:
            miss = series['det_t'][~series['det']] - series['t'][0]
            ax[1].plot(miss, np.zeros_like(miss), 'r|', ms=8, label='tag not detected')
        ax[1].set_xlabel('t [s]')
        ax[1].set_ylabel('drone - hover point [cm]')
        ax[1].legend(fontsize=8)
        ax[1].grid(alpha=0.3)
    bxy = series['boat_xy']
    ax[2].plot(bxy[:, 0], bxy[:, 1], lw=0.8)
    ax[2].plot(bxy[0, 0], bxy[0, 1], 'go', ms=4)
    ax[2].set_xlabel('world x [m]')
    ax[2].set_ylabel('world y [m]')
    ax[2].axis('equal')
    ax[2].set_title('boat track (start: green)')
    fig.suptitle(title, fontsize=9)
    fig.tight_layout()
    fig.savefig(path, dpi=90)
    plt.close(fig)


# ====================================================================================================== run
class Run:
    def __init__(self, a):
        self.a = a
        self.dir = os.path.join(os.path.expanduser(a.out_dir),
                                f'{datetime.now().strftime("%Y%m%d_%H%M%S")}_{a.name}')
        os.makedirs(self.dir, exist_ok=True)
        self.launch = None
        self.logf = open(os.path.join(self.dir, 'run.log'), 'w', encoding='utf-8')

    def log(self, s):
        line = f'[{datetime.now().strftime("%H:%M:%S")}] {s}'
        print(line, flush=True)
        self.logf.write(line + '\n')
        self.logf.flush()

    def launch_args(self):
        a = self.a
        # default arm UR5: the results in docs/tag_follow.md are for it (the launch default is the RB10)
        la = {'arm': a.arm, **({'drone': a.drone} if a.drone else {}), 'world': a.world, 'headless': 'true', 'aux_views': 'false', 'prop_spin': 'false',
              'drone_mode': a.drone_mode}
        if a.drone_mode == 'px4':
            la['drone_motion'] = a.drone_motion
            if a.drone_motion == 'follow':
                la['follow_mode'] = a.follow_mode
            if a.drone_camera or a.drone_motion == 'follow':
                la['drone_camera'] = 'true'
        for k, v in (('wave_gain', a.wave_gain), ('wind_speed', a.wind_speed), ('wind_gust', a.wind_gust)):
            if v is not None:
                la[k] = repr(float(v))
        if a.wave_direction_deg is not None:
            la['wave_direction'] = repr(math.radians(a.wave_direction_deg))
        if a.wind_direction_deg is not None:
            la['wind_direction'] = repr(math.radians(a.wind_direction_deg))
        if a.drone_mode == 'px4' and a.no_drone_wind:
            la['drone_wind'] = 'false'
        return la

    def launch_text(self):
        try:
            with open(os.path.join(self.dir, 'launch.log'), encoding='utf-8', errors='replace') as f:
                return ANSI.sub('', f.read())
        except OSError:
            return ''

    def start(self):
        if gazebo_servers() or sim_processes():
            raise RuntimeError('a simulation is already running '
                               f'{[(p, " ".join(read_argv(p))[:80]) for p in sim_processes()]}: stop it first')
        la = self.launch_args()
        cmd = ['ros2', 'launch', 'ocean_sim2sim_bringup', 'wamv_arm.launch.py'] + [f'{k}:={v}' for k, v in la.items()]
        self.log('launch: ' + ' '.join(cmd))
        f = open(os.path.join(self.dir, 'launch.log'), 'w', encoding='utf-8')
        self.launch = subprocess.Popen(cmd, stdout=f, stderr=subprocess.STDOUT, start_new_session=True)
        f.close()
        ready = 'PX4 drone flying' if self.a.drone_mode == 'px4' else 'scene ready without a drone'
        t0 = time.time()
        while ready not in self.launch_text():
            if self.launch.poll() is not None:
                raise RuntimeError(f'launch exited (code {self.launch.returncode}), see {self.dir}/launch.log')
            if time.time() - t0 > 400:
                raise RuntimeError(f'"{ready}" not in the launch log after 400 s')
            time.sleep(2.0)
        self.log(f'scene up after {time.time() - t0:.0f} s')
        return la

    def stop(self):
        if self.launch is not None:
            self.log('stopping the bringup')
            kill_group(self.launch, signal.SIGINT, 30.0)
            self.launch = None
        left = sweep(self.log)
        if left:
            self.log(f'WARNING: still running after the sweep: {left}')
        t0 = time.time()
        while gazebo_servers() and time.time() - t0 < 20:
            time.sleep(0.5)

    def reset(self, n):
        t0 = time.time()
        while True:
            res = n.call(n.reset_cli, Trigger.Request(), 400.0)
            if res.success:
                return json.loads(res.message)
            msg = res.message
            if 'nothing changed' in msg and time.time() - t0 < 300:
                time.sleep(3.0)
                continue
            raise RuntimeError(f'/sim/reset failed: {msg[:400]}')

    def episode(self, n, fr, k, la, reset_info):
        a = self.a
        n.clear()
        n.on = True
        t_start = n.sim_t
        retries, retry_times, guard_until = 0, [], -1.0
        wall0 = time.time()
        while n.sim_t - t_start < a.duration:
            if time.time() - wall0 > max(600.0, 30 * a.duration):
                raise RuntimeError('episode wall time limit (sim stalled?)')
            time.sleep(0.05)
            if not (a.retry and a.drone_mode == 'px4' and a.drone_motion != 'follow'):
                continue
            b, dr = n.boat_last, n.drone_last
            if b is None or dr is None or n.sim_t < guard_until:
                continue
            bp, byaw = fr.base(np.array([b], dtype=float))
            rel = to_base(np.array([dr[1:4]]), bp, byaw)[0]
            if REACH['x'][0] <= rel[0] <= REACH['x'][1] and REACH['y'][0] <= rel[1] <= REACH['y'][1]:
                continue
            # operator re-places the drone at the hover point of the boat now (world target, z kept)
            c, s = math.cos(byaw[0]), math.sin(byaw[0])
            pb = a.pos_base
            m = PointStamped()
            m.header.frame_id = 'world'
            m.point.x = float(bp[0, 0] + c * pb[0] - s * pb[1])
            m.point.y = float(bp[0, 1] + s * pb[0] + c * pb[1])
            m.point.z = float(reset_info['drone_world'][2])
            n.pub_target.publish(m)
            retries += 1
            retry_times.append(round(n.sim_t - t_start, 2))
            guard_until = n.sim_t + 3.0
            self.log(f'  retry {retries} at {n.sim_t - t_start:.1f} s: drone at base ({rel[0]:.3f}, {rel[1]:.3f})')
        n.on = False
        t_end = n.sim_t
        d = n.take()
        px4 = reset_info.get('px4') or {}
        follow = px4.get('follow') or {}
        ctx = {'t0': t_start, 't1': t_end, 'pos_base': a.pos_base, 'retries': retries, 'retry_times': retry_times,
               't_follow': t_start}
        if follow.get('mode') in ('sweep', 'sweep_y', 'sweep_x'):
            from ocean_sim2sim_follow import camera as camlib
            from ament_index_python.packages import get_package_share_directory
            cfg = camlib.load_config(os.path.join(get_package_share_directory('ocean_sim2sim_follow'), 'config',
                                                  'tag_follow.yaml'))
            key = 'sweep_x' if follow['mode'] == 'sweep_x' else 'sweep'
            sw = {**cfg['follow'][key], **(follow.get('sweep') or {})}
            ax = np.asarray(sw['axis'], dtype=float)
            ctx['sweep'] = {'axis': (ax / np.linalg.norm(ax)).tolist(), 'amplitude': float(sw['amplitude']),
                            'speed': float(sw['speed'])}
            # the follow node's sweep clock starts at its command (t_start in its status)
            ts = [s['t_start'] for s in d['status'] if s.get('t_start') is not None and str(s.get('mode', '')).startswith('sweep')]
            ctx['t_follow'] = ts[0] if ts else t_start
        m, series = metrics(d, fr, ctx, reset_info)
        np.savez_compressed(os.path.join(self.dir, f'ep{k}.npz'),
                            **{key: np.array(v, dtype=float) for key, v in d.items() if key in ('boat', 'drone', 'wind', 'clock')})
        with open(os.path.join(self.dir, f'ep{k}_status.jsonl'), 'w', encoding='utf-8') as f:
            for s in d['status']:
                f.write(json.dumps(s) + '\n')
        with open(os.path.join(self.dir, f'ep{k}_state.jsonl'), 'w', encoding='utf-8') as f:
            for s in d['state']:
                f.write(json.dumps(s) + '\n')
        plot(series, os.path.join(self.dir, f'ep{k}.png'), f'{a.name} episode {k}: {json.dumps(la)}')
        return m

    def run(self):
        a = self.a
        rclpy.init()
        n = Recorder()
        ex = MultiThreadedExecutor(num_threads=4)
        ex.add_node(n)
        th = threading.Thread(target=ex.spin, daemon=True)
        th.start()
        eps = []
        try:
            la = self.start()
            t0 = time.time()
            while n.urdf is None or n.sim_t is None:
                if time.time() - t0 > 60:
                    raise RuntimeError('no /robot_description or /clock')
                time.sleep(0.5)
            fr = Frames(n.urdf, base_link=BASE_LINK[a.arm])
            if a.drone_mode == 'px4':
                n.set_scene(a.pos_base)
            meta = {'name': a.name, 'args': vars(a), 'launch_args': la, 'reach_box': REACH, 'knocked_m': KNOCKED,
                    'started': datetime.now().isoformat(timespec='seconds')}
            with open(os.path.join(self.dir, 'meta.json'), 'w', encoding='utf-8') as f:
                json.dump(meta, f, indent=1)
            for k in range(a.episodes):
                w0 = time.time()
                info = self.reset(n)
                self.log(f'episode {k}: reset done ({time.time() - w0:.0f} s wall): '
                         f'{json.dumps({x: info.get(x) for x in ("drone_world", "phases")})} '
                         f'approach {json.dumps((info.get("px4") or {}).get("approach"))}')
                m = self.episode(n, fr, k, la, info)
                m['episode'], m['reset'] = k, info
                eps.append(m)
                with open(os.path.join(self.dir, 'episodes.jsonl'), 'a', encoding='utf-8') as f:
                    f.write(json.dumps(m) + '\n')
                self.log(f'episode {k}: ' + json.dumps({x: m.get(x) for x in ('rtf', 'boat', 'wind', 'drone', 'relative', 'tag')}))
        finally:
            n.on = False
            self.stop()
            ex.shutdown()
            th.join(timeout=2.0)
            n.destroy_node()
            if rclpy.ok():
                rclpy.shutdown()
        summary = summarize(eps)
        with open(os.path.join(self.dir, 'metrics.json'), 'w', encoding='utf-8') as f:
            json.dump({'summary': summary, 'episodes': eps}, f, indent=1)
        self.log('summary: ' + json.dumps(summary))
        self.log(f'done: {self.dir}')


def _get(m, path):
    for p in path.split('.'):
        if not isinstance(m, dict) or p not in m:
            return None
        m = m[p]
    return m


SUMMARY_KEYS = ['rtf', 'boat.drift_cm_s', 'boat.drift_dir_deg', 'boat.yaw_rate_deg_s', 'wind.speed_mean', 'wind.speed_std',
                'drone.tilt_deg.mean', 'drone.tilt_deg.max', 'drone.world_error_m.rms', 'drone.world_error_m.max',
                'drone.knocked', 'drone.knocked_time_pct', 'drone.speed_max_m_s', 'drone.accel_max_m_s2',
                'relative.xy_error_m.rms', 'relative.xy_error_m.max', 'relative.in_reach_xy_pct',
                'relative.in_reach_xyz_pct', 'relative.first_exit_s', 'relative.retries',
                'tag.detected_pct', 'tag.longest_gap_s', 'tag.measured_xy_noise_std_m', 'tag.measured_xy_bias_m',
                'tag.measured_heading_error_deg.rms', 'tag.filter_xy_error_m.rms', 'tag.filter_velocity_error_cm_s.rms',
                'tag.frame_to_setpoint_s.mean', 'tag.proc_ms.mean', 'tag.follow_states_pct']


def summarize(eps):
    out = {}
    for key in SUMMARY_KEYS:
        vals = [_get(m, key) for m in eps]
        vals = [v for v in vals if v is not None]
        if not vals:
            continue
        if all(isinstance(v, bool) for v in vals):
            out[key] = f'{sum(vals)}/{len(vals)}'
        elif all(isinstance(v, (int, float)) for v in vals):
            out[key] = {'mean': round(float(np.mean(vals)), 4), 'min': round(float(np.min(vals)), 4),
                        'max': round(float(np.max(vals)), 4)} if len(vals) > 1 else vals[0]
        else:
            out[key] = vals
    return out


def table(dirs):
    rows = []
    for d in dirs:
        try:
            with open(os.path.join(d, 'metrics.json'), encoding='utf-8') as f:
                s = json.load(f)['summary']
            with open(os.path.join(d, 'meta.json'), encoding='utf-8') as f:
                name = json.load(f)['name']
        except (OSError, KeyError, ValueError) as e:
            print(f'{d}: {e}', file=sys.stderr)
            continue
        rows.append((name, s))
    keys = [k for k in SUMMARY_KEYS if any(k in s for _, s in rows)]
    print('| key | ' + ' | '.join(n for n, _ in rows) + ' |')
    print('|---|' + '---|' * len(rows))
    for k in keys:
        cells = []
        for _, s in rows:
            v = s.get(k)
            cells.append('' if v is None else str(v['mean'] if isinstance(v, dict) and 'mean' in v and len(v) == 3 else v))
        print(f'| {k} | ' + ' | '.join(cells) + ' |')


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = p.add_subparsers(dest='cmd', required=True)
    r = sub.add_parser('run')
    r.add_argument('name')
    r.add_argument('--arm', choices=sorted(BASE_LINK), default='ur5', help='arm preset (default ur5: docs/tag_follow.md)')
    r.add_argument('--drone', default='', help='drone preset (empty = of the arm: ur5 iris, rb10 spry_plus_aruco)')
    r.add_argument('--world', default='empty_ocean_calm')
    r.add_argument('--wave-gain', type=float)
    r.add_argument('--wave-direction-deg', type=float)
    r.add_argument('--wind-speed', type=float)
    r.add_argument('--wind-direction-deg', type=float)
    r.add_argument('--wind-gust', type=float)
    r.add_argument('--no-drone-wind', action='store_true', help='wind on the boat only (launch drone_wind:=false)')
    r.add_argument('--drone-mode', choices=('px4', 'none'), default='px4')
    r.add_argument('--drone-motion', choices=('static', 'hover', 'follow'), default='static')
    r.add_argument('--follow-mode', choices=('hold', 'sweep_y', 'sweep_x', 'sweep'), default='hold',
                   help='sweep = sweep_y (old name)')
    r.add_argument('--drone-camera', action='store_true', help='camera + tag node watching (static drone)')
    r.add_argument('--episodes', type=int, default=1)
    r.add_argument('--duration', type=float, default=60.0, help='[s sim] per episode')
    r.add_argument('--pos-base', type=float, nargs=3, default=[0.55, 0.0, 0.75], metavar=('X', 'Y', 'Z'))
    r.add_argument('--retry', action='store_true')
    r.add_argument('--out-dir', default='~/ocean_sim2sim_reports/follow_eval')
    t = sub.add_parser('table')
    t.add_argument('dirs', nargs='+')
    a = p.parse_args()
    if a.cmd == 'table':
        table(a.dirs)
        return 0
    run = Run(a)

    def on_term(*_):
        raise KeyboardInterrupt
    signal.signal(signal.SIGTERM, on_term)
    try:
        run.run()
    except KeyboardInterrupt:
        run.log('interrupted')
        return 130
    except Exception as e:  # noqa: BLE001
        run.log(f'ERROR: {e!r}')
        raise
    return 0


if __name__ == '__main__':
    sys.exit(main())
