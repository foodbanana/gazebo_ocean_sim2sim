"""Evaluation matrix: the same drone placements and measurement seeds for every input condition.

For each placement i (scene draw_index = first + i) and each condition (base_level:drone_source), in this order
(conditions interleaved, so a slow drift of the scene affects all of them alike):

  scene params (seed, draw_index, drone_groups or drone_point) -> /sim/reset -> settle
  -> policy node params (base_level, drone_source, episode_seed = seed + i) -> /rl/start -> wait for /rl/episode

Every condition of placement i gets the same drone position: with --groups, placement i draws from the one group
groups[i % len(groups)] (a box group: the same draw for the same draw_index), and a named point drawn for the first
condition is given as drone_point to the others (the scene takes the groups and a group's points in turn at every
reset, so before 2026-12-29 the conditions of a placement got different groups and points with several groups).

Needs the scene (wamv_arm.launch.py ground_truth:=true arm_command:=stream) and rl_policy_node running.
One JSON line per episode (result + condition + reset answer) goes to --out; a table is printed at the end.

  ros2 run ocean_sim2sim_rl rl_eval --n 10 --conditions L2:model,L1:model,L1_truth:model --out t9_A.jsonl
"""
import argparse
import collections
import json
import os
import sys
import time

import rclpy
from rclpy.utilities import remove_ros_args
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rcl_interfaces.msg import Parameter as ParamMsg, ParameterType, ParameterValue
from rcl_interfaces.srv import SetParameters
from std_msgs.msg import String
from std_srvs.srv import Trigger

SCENE = '/ocean_sim2sim_scene'
POLICY = '/ocean_sim2sim_rl'


def pmsg(name, value):
    if isinstance(value, bool):
        v = ParameterValue(type=ParameterType.PARAMETER_BOOL, bool_value=value)
    elif isinstance(value, int):
        v = ParameterValue(type=ParameterType.PARAMETER_INTEGER, integer_value=value)
    elif isinstance(value, str):
        v = ParameterValue(type=ParameterType.PARAMETER_STRING, string_value=value)
    elif isinstance(value, list):
        v = ParameterValue(type=ParameterType.PARAMETER_STRING_ARRAY, string_array_value=[str(x) for x in value])
    else:
        raise TypeError(f'{name}: {value!r}')
    return ParamMsg(name=name, value=v)


class Eval(Node):
    def __init__(self):
        super().__init__('rl_eval', parameter_overrides=[Parameter('use_sim_time', value=True)])
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)
        self.last = None
        self.create_subscription(String, '/rl/episode', self._on_episode, latched)
        self.reset = self.create_client(Trigger, '/sim/reset')
        self.start = self.create_client(Trigger, '/rl/start')
        self.set_scene = self.create_client(SetParameters, f'{SCENE}/set_parameters')
        self.set_policy = self.create_client(SetParameters, f'{POLICY}/set_parameters')

    def _on_episode(self, msg):
        self.last = msg.data

    def call(self, cli, req, timeout=180.0):
        if not cli.wait_for_service(timeout_sec=30.0):
            raise RuntimeError(f'{cli.srv_name} not available')
        f = cli.call_async(req)
        t = time.time()
        while not f.done() and time.time() - t < timeout:
            rclpy.spin_once(self, timeout_sec=0.05)
        if not f.done():
            raise RuntimeError(f'{cli.srv_name}: no answer in {timeout} s')
        return f.result()

    def set_params(self, cli, **kw):
        r = self.call(cli, SetParameters.Request(parameters=[pmsg(k, v) for k, v in kw.items()]))
        bad = [f'{k}: {x.reason}' for k, x in zip(kw, r.results) if not x.successful]
        if bad:
            raise RuntimeError(f'{cli.srv_name}: {bad}')

    def sleep_sim(self, seconds):
        t0 = self.get_clock().now().nanoseconds
        while (self.get_clock().now().nanoseconds - t0) / 1e9 < seconds:
            rclpy.spin_once(self, timeout_sec=0.05)

    def episode(self, timeout):
        prev = self.last
        while True:
            r = self.call(self.start, Trigger.Request())
            if r.success:
                break
            self.get_logger().warn(f'/rl/start refused: {r.message}')
            self.sleep_sim(1.0)
        t = time.time()
        while self.last == prev and time.time() - t < timeout:
            rclpy.spin_once(self, timeout_sec=0.05)
        return None if self.last == prev else json.loads(self.last)


def table(rows, conditions):
    out = [f'{"condition":<18} {"n":>3} {"success":>8}  failures']
    for c in conditions:
        rs = [r for r in rows if r['condition'] == c]
        if not rs:
            continue
        ok = sum(r['success'] for r in rs)
        fails = collections.Counter(','.join(r['reasons']) for r in rs if not r['success'])
        out.append(f'{c:<18} {len(rs):>3} {ok:>3}/{len(rs):<4}  ' + ', '.join(f'{k} {v}' for k, v in fails.most_common()))
    return '\n'.join(out)


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--n', type=int, default=5, help='placements')
    ap.add_argument('--first', type=int, default=0, help='draw_index of the first placement')
    ap.add_argument('--conditions', default='L2:model,L1:model,L1_truth:model', help='base_level:drone_source,...')
    ap.add_argument('--groups', default='A', help='scene drone_groups (comma separated), used when --points is empty: '
                                               'placement i draws from groups[i % len(groups)]')
    ap.add_argument('--points', default='', help='named drone points (comma separated), taken in turn')
    ap.add_argument('--scene-seed', type=int, default=0, help='scene seed (placements)')
    ap.add_argument('--hover-preset', default='', help='drone_motion:=hover: small, mid or big (empty: unchanged)')
    ap.add_argument('--follow-mode', default='', help='drone_motion:=follow: hold, sweep_y or sweep_x (empty: unchanged)')
    ap.add_argument('--seed', type=int, default=0, help='measurement seed of placement i = seed + i')
    ap.add_argument('--settle', type=float, default=1.0, help='sim seconds between /sim/reset and /rl/start')
    ap.add_argument('--timeout', type=float, default=60.0, help='wall seconds per episode')
    ap.add_argument('--reset-tries', type=int, default=5,
                    help='failed /sim/reset calls in a row before giving up (the scene starts the drone over each time)')
    ap.add_argument('--out', default='', help='JSON lines file (appended)')
    a = ap.parse_args(remove_ros_args(argv if argv is not None else sys.argv)[1:])
    conditions = [c.strip() for c in a.conditions.split(',') if c.strip()]
    for c in conditions:
        if c.count(':') != 1:
            ap.error(f'condition {c!r}: base_level:drone_source')
    points = [p for p in a.points.split(',') if p]
    groups = [g for g in a.groups.split(',') if g]

    rclpy.init(args=argv)
    node = Eval()
    rows = []
    out = open(os.path.expanduser(a.out), 'a') if a.out else None
    try:
        for i in range(a.n):
            k = a.first + i
            group = [groups[i % len(groups)]] if groups else []
            fixed = ''                # named point drawn for the first condition of this placement
            for c in conditions:
                level, source = c.split(':')
                scene = {'seed': a.scene_seed, 'draw_index': k}
                if a.hover_preset:
                    scene['hover_preset'] = a.hover_preset
                if a.follow_mode:
                    scene['follow_mode'] = a.follow_mode
                if points:
                    scene['drone_point'] = points[i % len(points)]
                else:
                    scene.update(drone_point=fixed, drone_groups=group)
                node.set_params(node.set_scene, **scene)
                for attempt in range(1, a.reset_tries + 1):
                    r = node.call(node.reset, Trigger.Request())
                    if r.success:
                        break
                    node.get_logger().warn(f'/sim/reset failed ({attempt}/{a.reset_tries}): {r.message}')
                    if attempt == a.reset_tries:
                        raise RuntimeError(f'/sim/reset failed {a.reset_tries} times in a row: {r.message}')
                    node.sleep_sim(2.0)
                info = json.loads(r.message)
                name = info.get('drone_target') or ''
                if not points and not fixed and info.get('drone_group') and not name.endswith('_box'):
                    fixed = name
                node.sleep_sim(a.settle)
                node.set_params(node.set_policy, base_level=level, drone_source=source, episode_seed=a.seed + i)
                e = node.episode(a.timeout)
                if e is None:
                    node.get_logger().error(f'placement {k} {c}: no episode result in {a.timeout} s')
                    continue
                e.update(condition=c, placement=k, reset={key: info.get(key) for key in (
                    'seed', 'draw_index', 'drone_group', 'drone_target', 'drone_grasp_base', 'drone_yaw_offset_deg',
                    'drone_labels', 'drone_motion', 'hover_preset', 'approach')})
                rows.append(e)
                print(f'placement {k} {c:<16} {"SUCCESS" if e["success"] else ",".join(e["reasons"]):<22} '
                      f'{e["duration_s"]:5.2f} s  grasp {info.get("drone_grasp_base")} yaw '
                      f'{info.get("drone_yaw_offset_deg")}', flush=True)
                if out:
                    out.write(json.dumps(e) + '\n')
                    out.flush()
    finally:
        if out:
            out.close()
        try:                          # the scene back to its own draws for manual resets
            node.set_params(node.set_scene, drone_point='', draw_index=-1)
        except Exception as e:        # noqa: BLE001  (shutting down)
            print(f'could not restore the scene draw params: {e}', flush=True)
        print(table(rows, conditions), flush=True)
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
