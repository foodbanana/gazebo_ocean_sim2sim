#!/usr/bin/env python3
"""Arm checks on the boat in Gazebo, the same tests as drone_grasp_rl scripts/check_arm_assembly.py (Isaac, base fixed
on the ground) where they apply. Starts its own headless sim (calm water, no drone) with arm:=<arm>, drives the arm
only through the public interface (/joint_command, /gripper/command) and prints PASS / FAIL / INFO:

  names   arm joints, gripper leader and its mimic joints on /joint_state_broadcaster/joint_states
  poses   three held poses (Isaac frame-check poses, gripper open): joint error after 1 s still   (< 0.1 deg)
  sag     stretched pose (shoulder 90 deg) with the tool: joint error (< 0.1 deg), shoulder torque (< rated) and the
          boat pitch it causes (INFO)
  step    +0.5 deg on every arm joint from the home pose: settle to 2 % (< 0.5 s) and overshoot (< 5 %); the command
          goes through the interface (30 Hz loop, 33 ms interpolation), as a policy's would
  close   gripper close with the profile: end 62 .. 65.1 deg, 62 deg in 1.9 .. 2.4 s, mimic error < 1.5 deg,
          arm still (TCP moves < 0.5 mm, from the joint states and the URDF)
  open    reopens below 2 deg within 2.6 s
  camera  one wrist image + camera_info (INFO: fx, size; image saved)
  boat    boat height / pitch / roll at rest with this arm, home pose (INFO)

The deck AprilTag (plate on a 0.40 m post at the bow) is left out by default (xacro apriltag:=false): the Isaac check
has no obstacle, and its second pose passes through the plate (RB10: 957 N on link6, protective stop). --apriltag keeps it.

  ros2 run ocean_sim2sim_bringup check_arm.py                 # arm:=rb10
  ros2 run ocean_sim2sim_bringup check_arm.py --arm ur5
Report: ~/ocean_sim2sim_reports/check_arm/<time>_<arm>/ (report.txt, results.json, wrist.png, launch.log).
"""
import argparse
import json
import math
import os
import subprocess
import sys
import time

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from nav_msgs.msg import Odometry
from sensor_msgs.msg import CameraInfo, Image, JointState
from std_msgs.msg import Bool, Float64, String

from ocean_sim2sim_interface.kinematics import Chain
from ocean_sim2sim_recording.proc import gazebo_servers, kill_group

# per arm: joints, home, stretched, poses [deg]; rated torque [N m]; links for the TCP check
ARMS = {
    'rb10': dict(joints=['base', 'shoulder', 'elbow', 'wrist1', 'wrist2', 'wrist3'],
                 home=[0, 0, 90, 0, 90, 0], stretched=[0, 90, 0, 0, 0, 0],
                 poses=[[0, 0, 90, 0, 90, 0], [30, 45, 60, -20, 70, 40], [-60, 20, 110, 30, 100, -90]],
                 rated=[281, 281, 140, 51, 51, 51], root='link0'),
    'ur5': dict(joints=['shoulder_pan_joint', 'shoulder_lift_joint', 'elbow_joint', 'wrist_1_joint', 'wrist_2_joint',
                        'wrist_3_joint'],
                home=[0, -90, 90, -90, -90, 0], stretched=[0, -90, 0, -90, 0, 0],
                poses=[[0, -90, 90, -90, -90, 0], [30, -60, 60, -110, -70, 40], [-60, -100, 110, -60, -100, -90]],
                rated=[150, 150, 150, 28, 28, 28], root='robot_mount'),
}
GRIP, MIMIC, TCP = 'rh_r1_joint', ['rh_r2', 'rh_l1', 'rh_l2'], 'rh_p12_rn_tcp'
RAW_MAX, MOVE_SPEED = 1150.0, 0.6          # gripper raw closed; arm moves between poses at this joint speed [rad/s]


class Io(Node):
    def __init__(self):
        super().__init__('check_arm', parameter_overrides=[Parameter('use_sim_time', value=True)])
        self.js = None
        self.hist = []                       # (t, {name: (pos, vel, eff)}) all joints
        self.odom = []                       # (t, z, roll, pitch)
        self.img = self.info = self.urdf = None
        self.pstop = False
        self.create_subscription(JointState, '/joint_state_broadcaster/joint_states', self.on_js, 200)
        self.create_subscription(Odometry, '/sim/boat_odometry', self.on_odom, 50)
        self.create_subscription(Image, '/cam/wrist/color/image_raw', lambda m: setattr(self, 'img', m), 2)
        self.create_subscription(CameraInfo, '/cam/wrist/color/camera_info', lambda m: setattr(self, 'info', m), 2)
        self.create_subscription(Bool, '/protective_stop', lambda m: setattr(self, 'pstop', self.pstop or m.data), 10)
        lat = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(String, '/robot_description', lambda m: setattr(self, 'urdf', m.data), lat)
        self.arm_pub = self.create_publisher(JointState, '/joint_command', 10)
        self.grip_pub = self.create_publisher(Float64, '/gripper/command', 10)

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def on_js(self, m):
        t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        d = {n: (m.position[i], m.velocity[i] if m.velocity else 0.0, m.effort[i] if m.effort else 0.0)
             for i, n in enumerate(m.name)}
        self.js = d
        self.hist.append((t, d))
        if len(self.hist) > 20000:
            del self.hist[:5000]

    def on_odom(self, m):
        q = m.pose.pose.orientation
        roll = math.atan2(2 * (q.w * q.x + q.y * q.z), 1 - 2 * (q.x * q.x + q.y * q.y))
        pitch = math.asin(max(-1.0, min(1.0, 2 * (q.w * q.y - q.z * q.x))))
        self.odom.append((self.now(), m.pose.pose.position.z, roll, pitch))
        if len(self.odom) > 20000:
            del self.odom[:5000]


class Check:
    def __init__(self, io, arm):
        self.io, self.a = io, ARMS[arm]
        self.J = self.a['joints']
        self.results = []

    def spin(self, sim_s):
        t_end = self.io.now() + sim_s
        while rclpy.ok() and self.io.now() < t_end:
            rclpy.spin_once(self.io, timeout_sec=0.05)

    def q(self):
        return np.array([self.io.js[n][0] for n in self.J])

    def send(self, q):
        self.io.arm_pub.publish(JointState(name=self.J, position=[float(v) for v in q]))

    def move(self, q_goal, settle=1.0):
        """Ramp the command to q_goal at MOVE_SPEED (as a teleop would), then wait."""
        q0, q_goal = self.q(), np.asarray(q_goal, dtype=float)
        T = max(float(np.abs(q_goal - q0).max()) / MOVE_SPEED, 0.1)
        t0 = self.io.now()
        while True:
            u = min((self.io.now() - t0) / T, 1.0)
            self.send(q0 + u * (q_goal - q0))
            self.spin(1 / 30)
            if u >= 1.0:
                break
        self.spin(settle)

    def add(self, name, ok, info):
        tag = 'INFO' if ok is None else ('PASS' if ok else 'FAIL')
        self.results.append({'test': name, 'result': tag, 'info': info})
        print(f'{tag:4s} {name:7s} {info}', flush=True)

    def mean_window(self, sim_s, key=0):
        t1 = self.io.hist[-1][0]
        rows = [d for t, d in self.io.hist if t >= t1 - sim_s]
        return {n: float(np.mean([r[n][key] for r in rows])) for n in rows[0]}

    def run(self, out_dir):
        io, J, a = self.io, self.J, self.a
        rad = np.radians
        # names
        names = set(io.js)
        missing = [n for n in J + [GRIP] + MIMIC if n not in names]
        self.add('names', not missing, f'{len(names)} joints on the state topic' + (f', missing {missing}' if missing else ''))
        # boat at rest, home pose
        self.move(rad(a['home']), settle=4.0)
        od = np.array([o for o in io.odom if o[0] >= io.now() - 3.0])
        self.add('boat', None, f'home pose, at rest: height {od[:, 1].mean():.4f} m, roll {math.degrees(od[:, 2].mean()):.3f} '
                 f'deg, pitch {math.degrees(od[:, 3].mean()):.3f} deg')
        pitch_home = od[:, 3].mean()
        # poses
        worst = 0.0
        for p in a['poses']:
            self.move(rad(p), settle=1.5)
            m = self.mean_window(0.5)
            worst = max(worst, float(np.max(np.abs(np.degrees([m[n] for n in J]) - np.asarray(p)))))
        self.add('poses', worst < 0.1, f'worst joint error {worst:.4f} deg (3 poses, 1.5 s after the move)')
        # sag
        self.move(rad(a['stretched']), settle=3.0)
        m, e = self.mean_window(0.5), self.mean_window(0.5, key=2)
        err = np.abs(np.degrees([m[n] for n in J]) - np.asarray(a['stretched']))
        tau = np.array([e[n] for n in J])
        od = np.array([o for o in io.odom if o[0] >= io.now() - 1.0])
        ok = err.max() < 0.1 and abs(tau[1]) < a['rated'][1]
        self.add('sag', ok, f'joint error {np.round(err, 4).tolist()} deg; holding torque {np.round(tau, 1).tolist()} N m '
                 f'(rated shoulder {a["rated"][1]}); boat pitch {math.degrees(od[:, 3].mean() - pitch_home):+.2f} deg vs home')
        # step
        home = rad(a['home'])
        self.move(home, settle=2.0)
        s0, t0 = self.q(), io.now()
        self.send(home + rad(0.5))
        self.spin(1.5)
        tr = [(t, np.array([d[n][0] for n in J])) for t, d in io.hist if t >= t0]
        ts = np.array([t for t, _ in tr]) - t0
        frac = (np.array([q for _, q in tr]) - s0) / (tr[-1][1] - s0)
        settle = []
        for j in range(len(J)):
            out = np.where(np.abs(frac[:, j] - 1.0) > 0.02)[0]
            settle.append(0.0 if not len(out) else float(ts[min(out[-1] + 1, len(ts) - 1)]))
        over = (frac.max(axis=0) - 1.0) * 100
        self.add('step', max(settle) < 0.5 and over.max() < 5.0,
                 f'settle {np.round(settle, 3).tolist()} s, overshoot {np.round(over, 2).tolist()} % (incl. the interface '
                 f'loop and 33 ms interpolation)')
        # close / open
        chain = Chain(io.urdf, a['root'], TCP) if io.urdf else None
        q_arm0 = self.q()
        t0 = io.now()
        io.grip_pub.publish(Float64(data=RAW_MAX))
        self.spin(3.5)
        rows = [(t - t0, d) for t, d in io.hist if t >= t0]
        g = np.array([math.degrees(d[GRIP][0]) for _, d in rows])
        tt = np.array([t for t, _ in rows])
        t62 = float(tt[np.argmax(g >= 62.0)]) if (g >= 62.0).any() else None
        mimic = max(abs(math.degrees(d[n][0] - d[GRIP][0])) for _, d in rows for n in MIMIC)
        tcp_move = float('nan')
        if chain is not None:
            p0 = chain.fk(q_arm0)[:3, 3]
            tcp_move = max(float(np.linalg.norm(chain.fk(np.array([d[n][0] for n in J]))[:3, 3] - p0)) for _, d in rows)
        ok = 62.0 <= g[-1] <= 65.1 and t62 is not None and 1.9 <= t62 <= 2.4 and mimic < 1.5 and tcp_move < 0.0005
        self.add('close', ok, f'end {g[-1]:.1f} deg, 62 deg at {None if t62 is None else round(t62, 2)} s, mimic error '
                 f'{mimic:.2f} deg, TCP moved {tcp_move * 1000:.3f} mm')
        t0 = io.now()
        io.grip_pub.publish(Float64(data=0.0))
        self.spin(3.0)
        rows = [(t - t0, math.degrees(d[GRIP][0])) for t, d in io.hist if t >= t0]
        t_open = next((t for t, v in rows if v < 2.0), None)
        self.add('open', t_open is not None and t_open <= 2.6, f'below 2 deg at {None if t_open is None else round(t_open, 2)} s')
        # camera
        if io.img is not None and io.info is not None:
            im = np.frombuffer(io.img.data, np.uint8).reshape(io.img.height, io.img.step)[:, :io.img.width * 3]
            try:
                import cv2
                cv2.imwrite(os.path.join(out_dir, 'wrist.png'), cv2.cvtColor(im.reshape(io.img.height, io.img.width, 3),
                                                                             cv2.COLOR_RGB2BGR))
            except ImportError:
                pass
            k = io.info.k
            self.add('camera', None, f'{io.img.width}x{io.img.height}, fx {k[0]:.3f} fy {k[4]:.3f} cx {k[2]:.3f} '
                     f'cy {k[5]:.3f}, frame {io.img.header.frame_id}')
        else:
            self.add('camera', False, 'no wrist image / camera_info')
        self.add('pstop', not io.pstop, 'protective stop ' + ('TRIGGERED' if io.pstop else 'never triggered'))


def main():
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    ap.add_argument('--arm', default='rb10', choices=sorted(ARMS))
    ap.add_argument('--world', default='empty_ocean_calm')
    ap.add_argument('--apriltag', action='store_true', help='keep the deck AprilTag (default: none, as the Isaac check)')
    ap.add_argument('--out-dir', default=os.path.expanduser('~/ocean_sim2sim_reports/check_arm'))
    a = ap.parse_args()
    if gazebo_servers():
        sys.exit(f'ABORT: a Gazebo server is already running (pids {gazebo_servers()}); two servers spoil the results')
    out = os.path.join(a.out_dir, time.strftime('%Y%m%d_%H%M%S') + f'_{a.arm}')
    os.makedirs(out, exist_ok=True)
    log_path = os.path.join(out, 'launch.log')
    la = [f'arm:={a.arm}', 'headless:=true', 'aux_views:=false', 'drone_mode:=none', f'world:={a.world}']
    if not a.apriltag:
        la.append('xacro_args:=apriltag:=false')
    with open(log_path, 'w') as log:
        launch = subprocess.Popen(['ros2', 'launch', 'ocean_sim2sim_bringup', 'wamv_arm.launch.py'] + la, stdout=log,
                                  stderr=subprocess.STDOUT, start_new_session=True)
    rclpy.init()
    io = Io()
    chk = Check(io, a.arm)
    try:
        t0 = time.time()
        while 'scene ready' not in open(log_path, errors='replace').read():
            if launch.poll() is not None or time.time() - t0 > 300:
                raise SystemExit(f'sim not ready (see {log_path})')
            time.sleep(1.0)
        while io.js is None or io.urdf is None or not io.odom:
            rclpy.spin_once(io, timeout_sec=0.2)
        chk.spin(2.0)
        chk.run(out)
    finally:
        with open(os.path.join(out, 'results.json'), 'w') as f:
            json.dump({'arm': a.arm, 'launch_args': la, 'results': chk.results}, f, indent=1)
        with open(os.path.join(out, 'report.txt'), 'w') as f:
            f.writelines(f"{r['result']:4s} {r['test']:7s} {r['info']}\n" for r in chk.results)
        io.destroy_node()
        rclpy.shutdown()
        kill_group(launch)
        print(f'report: {out}')


if __name__ == '__main__':
    main()
