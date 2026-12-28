#!/usr/bin/env python3
"""Check the PX4 SITL drone in Gazebo without a policy (Gazebo version of drone_grasp_rl scripts/check_px4.py).

Starts its own headless sim (calm water, arm still at its start pose, drone_mode px4) and measures:

  1. air start: sim time until the scene reports the drone flying, and its phases (PX4 restart, arm, release, settle)
  2. hover: static for --hover-time s (error to the target: mean, per-axis RMS, 3D RMS; tilt), then each moving
     preset (small, mid, big) for --preset-time s, the first 1 s left out (PX4 gets position setpoints only, so moving
     presets lag a little; information only, as in Isaac)
  3. command: drone_cmd.py goto 5 cm above the target (the CLI path); reached within 2 cm in 10 s
  4. reset: /sim/reset (air start again at a new point), then a short static hover
  5. motor stop: /sim/drone_kill (the drone falls), 1 s later /sim/reset: the drone must fly again

Isaac Lab reference (drone_grasp_rl fde9169, PhysX, PX4 SITL): static RMS 15-18 mm (SPRY+, Mavic 3), 19-21 mm
(Iris), tilt 0.25 deg. Gazebo has no ground take-off: the drone starts in the air from an anchor (docs/drone_px4.md 3).
Needs the venv with pymavlink (README) and PX4-Autopilot (px4_dir). Do not run it while another PX4 SITL uses the
ports (another Isaac or Gazebo PX4 run): PX4 then fails with "Address already in use".

  ros2 run ocean_sim2sim_drone check_px4.py                       # arm rb10 -> drone spry_plus_aruco
  ros2 run ocean_sim2sim_drone check_px4.py --drone iris --arm ur5
Report: ~/ocean_sim2sim_reports/check_px4/<time>_<drone>/ (report.json, launch.log, state.jsonl). Exit 0 = all PASS.
"""
import argparse
import ast
import json
import math
import os
import re
import signal
import subprocess
import sys
import time
from datetime import datetime

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from std_msgs.msg import String
from std_srvs.srv import Trigger

STATIC_RMS_MAX = 0.025       # [m] 3D RMS to the target, static hover (Isaac 15-21 mm)
TILT_MEAN_MAX = 1.0          # [deg]
GOTO_TOL, GOTO_TIME = 0.02, 10.0


def tilt_deg(q):
    w, x, y, z = q
    return math.degrees(math.acos(max(-1.0, min(1.0, 1 - 2 * (x * x + y * y)))))


class Checker(Node):
    def __init__(self, out):
        super().__init__('check_px4', parameter_overrides=[Parameter('use_sim_time', value=True)])
        self.state = None
        self.rec = None
        self.log = open(os.path.join(out, 'state.jsonl'), 'w')
        self.create_subscription(String, '/drone/px4/state', self._on_state, 50)
        self.ref_pub = self.create_publisher(String, '/drone/px4/reference_cmd', 10)
        self.cli = {n: self.create_client(Trigger, f'/sim/{n}') for n in ('reset', 'drone_kill')}

    def _on_state(self, m):
        s = json.loads(m.data)
        self.state = s
        self.log.write(m.data + '\n')
        if self.rec is not None and s.get('true_position') and s.get('target'):
            self.rec.append((s['t'], *s['true_position'], *s['target'], tilt_deg(s['true_quat_wxyz'])))

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def wait_sim(self, dt):
        t1 = self.now()
        while self.now() < t1 + dt:
            rclpy.spin_once(self, timeout_sec=0.05)

    def record(self, dt):
        self.rec = []
        self.wait_sim(dt)
        a, self.rec = np.array(self.rec), None
        return a

    def call(self, name, timeout=240.0):
        c = self.cli[name]
        if not c.wait_for_service(timeout_sec=30.0):
            raise RuntimeError(f'/sim/{name} not available')
        while True:
            fut = c.call_async(Trigger.Request())
            rclpy.spin_until_future_complete(self, fut, timeout_sec=timeout)
            r = fut.result()
            if r is None:
                raise RuntimeError(f'/sim/{name}: no answer in {timeout} s')
            if r.success or 'not ready' not in r.message:
                return r
            time.sleep(2.0)

    def reference(self, **kw):
        self.ref_pub.publish(String(data=json.dumps(kw)))


def stats(a):
    """a rows: t, true xyz, target xyz, tilt -> dict."""
    e = a[:, 1:4] - a[:, 4:7]
    return {'samples': len(a), 'seconds': round(float(a[-1, 0] - a[0, 0]), 2),
            'mean_error_mm': (e.mean(0) * 1000).round(1).tolist(),
            'rms_axis_mm': (np.sqrt((e ** 2).mean(0)) * 1000).round(1).tolist(),
            'rms_mm': round(float(np.sqrt((e ** 2).sum(1).mean()) * 1000), 1),
            'max_mm': round(float(np.linalg.norm(e, axis=1).max() * 1000), 1),
            'tilt_mean_deg': round(float(a[:, 7].mean()), 2), 'tilt_max_deg': round(float(a[:, 7].max()), 2)}


def flying_info(log_path, after=0):
    """Scene log 'PX4 drone flying: {...}, phases {...}' lines after character offset `after` -> (info, phases, end)."""
    txt = open(log_path, errors='replace').read()
    txt = re.sub(r'\x1b\[[0-9;]*m', '', txt)
    for m in re.finditer(r'PX4 drone flying: (\{.*?\}), phases (\{.*?\})\s*$', txt[after:], re.M):
        return ast.literal_eval(m.group(1)), ast.literal_eval(m.group(2)), after + m.end()
    return None, None, after


def main():
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    ap.add_argument('--arm', default='rb10')
    ap.add_argument('--drone', default='', help='drone preset (empty = of the arm)')
    ap.add_argument('--world', default='empty_ocean_calm')
    ap.add_argument('--hover-time', type=float, default=30.0)
    ap.add_argument('--preset-time', type=float, default=8.0)
    ap.add_argument('--launch-args', nargs='*', default=[], help='extra launch args name:=value')
    ap.add_argument('--report-dir', default='~/ocean_sim2sim_reports/check_px4')
    a = ap.parse_args()
    name = a.drone or f'{a.arm}_default'
    out = os.path.join(os.path.expanduser(a.report_dir), datetime.now().strftime('%Y%m%d_%H%M%S') + f'_{name}')
    os.makedirs(out, exist_ok=True)
    log_path = os.path.join(out, 'launch.log')
    la = ['headless:=true', 'aux_views:=false', 'drone_mode:=px4', 'drone_motion:=static', 'prop_spin:=false',
          f'world:={a.world}', f'arm:={a.arm}'] + ([f'drone:={a.drone}'] if a.drone else []) + a.launch_args
    proc = subprocess.Popen(['ros2', 'launch', 'ocean_sim2sim_bringup', 'wamv_arm.launch.py'] + la,
                            stdout=open(log_path, 'w'), stderr=subprocess.STDOUT, start_new_session=True)
    rep = {'launch_args': la, 'checks': {}}
    checks = rep['checks']

    def check(key, ok, **info):
        """ok None = information only."""
        checks[key] = {'pass': None if ok is None else bool(ok), **info}
        print(f"[{'INFO' if ok is None else 'PASS' if ok else 'FAIL'}] {key}: {json.dumps(info)}", flush=True)

    rclpy.init()
    n = Checker(out)
    try:
        # 1. air start
        t0, pos = time.time(), 0
        while True:
            rclpy.spin_once(n, timeout_sec=0.2)
            info, phases, pos = flying_info(log_path)
            if info is not None:
                break
            txt = open(log_path, errors='replace').read()
            if time.time() - t0 > 600 or proc.poll() is not None or 'Traceback' in txt or 'did not reach' in txt:
                raise RuntimeError('no air start; last log:\n' + txt[-3000:])
        af = re.search(r'PX4 airframe params from ([^:]+): (\{.*\})', open(log_path, errors='replace').read())
        rep['airframe_params'] = {'flight_file': os.path.basename(os.path.dirname(af.group(1))) + '/'
                                  + os.path.basename(af.group(1)), **json.loads(af.group(2))} if af else None
        check('air_start', True, sim_time_s=round(n.now(), 1), release_thrust_n=info.get('release_thrust_n'),
              settle_error_m=info.get('settle_error'), phases_s={k: round(v, 2) for k, v in phases.items()})
        # 2. hover
        s = stats(n.record(a.hover_time))
        check('hover_static', s['rms_mm'] <= STATIC_RMS_MAX * 1000 and s['tilt_mean_deg'] <= TILT_MEAN_MAX, **s)
        for p in ('small', 'mid', 'big'):
            n.reference(mode='hover', preset=p, seed=1)
            n.wait_sim(1.0)
            s = stats(n.record(a.preset_time - 1.0))
            check(f'hover_{p}', None, **s)
        n.reference(mode='static')
        n.wait_sim(3.0)
        # 3. command: goto 5 cm up through the CLI
        tgt = list(n.state['target'])
        goal = [tgt[0], tgt[1], tgt[2] + 0.05]
        r = subprocess.run(['ros2', 'run', 'ocean_sim2sim_drone', 'drone_cmd.py', 'goto'] + [f'{v:.4f}' for v in goal],
                           capture_output=True, text=True, timeout=60)
        t_cmd, reached = n.now(), None
        while n.now() < t_cmd + GOTO_TIME:
            rclpy.spin_once(n, timeout_sec=0.05)
            p = n.state['true_position']
            if reached is None and math.dist(p, goal) < GOTO_TOL:
                reached = n.now() - t_cmd
        check('command_goto_5cm', reached is not None, reached_s=None if reached is None else round(reached, 2),
              answer=r.stdout.strip()[-200:])
        # 4. reset
        t_r = n.now()
        r = n.call('reset')
        msg = json.loads(r.message) if r.message.startswith('{') else {'message': r.message}
        n.wait_sim(2.0)
        s = stats(n.record(10.0)) if r.success else None
        check('reset', r.success and s is not None and s['rms_mm'] <= STATIC_RMS_MAX * 1000,
              sim_s=round(n.now() - t_r, 1), phases_s=msg.get('phases'),
              settle_error_m=(msg.get('px4') or {}).get('settle_error'), hover_after=s)
        # 5. motor stop, then reset
        k = n.call('drone_kill')
        n.wait_sim(1.0)
        z_fall = n.state['true_position'][2]
        r = n.call('reset')
        n.wait_sim(2.0)
        s = stats(n.record(5.0)) if r.success else None
        check('motor_stop_then_reset', k.success and r.success and s is not None and s['rms_mm'] <= 2 * STATIC_RMS_MAX * 1000,
              kill=k.success, z_after_1s_m=round(z_fall, 3), reset=r.success,
              reset_message=None if r.success else r.message[-300:], hover_after=s)
    except Exception as e:  # noqa: BLE001
        check('run', False, error=str(e)[-2000:])
    finally:
        n.log.close()
        rep['all_pass'] = all(c['pass'] for c in checks.values() if c['pass'] is not None)
        with open(os.path.join(out, 'report.json'), 'w') as f:
            json.dump(rep, f, indent=2)
        for sig in (signal.SIGINT, signal.SIGTERM, signal.SIGKILL):
            try:
                os.killpg(proc.pid, sig)
            except ProcessLookupError:
                break
            try:
                proc.wait(timeout=30)
                break
            except subprocess.TimeoutExpired:
                pass
        n.destroy_node()
        rclpy.shutdown()
    judged = [c['pass'] for c in checks.values() if c['pass'] is not None]
    print(f"{sum(judged)}/{len(judged)} passed, report {out}")
    sys.exit(0 if rep['all_pass'] else 1)


if __name__ == '__main__':
    main()
