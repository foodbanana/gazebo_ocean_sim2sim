"""Keys of the scene terminal (wamv_arm.launch.py ``keys:=true``): the scene, the drone.

    r  reset: arm to the start pose, drone flown to a new position, protective stop cleared. A running RL policy
       episode is stopped first (/rl/stop), so the reset never fights the policy
    k  drone motors off (/sim/drone_kill)
    i  scene state: last reset (drone group, point, yaw), PX4 (mode, armed, position, target), policy node up or not
    h  this help

The keys of the policy (start, stop, inputs) are in the rl_policy_node terminal. Children of ros2 launch get no
keyboard, so the launch process reads the keys itself and calls the services from the launch's own ROS node
(launch_ros ``get_ros_node``; its executor thread answers the calls). Same keys as record_toggle.py (r reset, k motors
off); the Korean layout works too (ㄱ, ㅏ, ㅑ, ㅗ).
"""

import json
import threading
import time

from std_msgs.msg import String
from std_srvs.srv import Trigger

from .keys import KeyReader

HELP = ("[scene keys] r reset (stops a running policy first) | k drone motors off | i scene state | h help   "
        "(policy keys: in the rl_policy_node terminal)")


def say(text):
    print(f'\n{text}', flush=True)


class SceneKeys:
    def __init__(self, node):
        self.node = node
        self.reset_cli = node.create_client(Trigger, '/sim/reset')
        self.kill_cli = node.create_client(Trigger, '/sim/drone_kill')
        self.stop_cli = node.create_client(Trigger, '/rl/stop')
        self.px4 = None
        self.last_reset = None
        self.busy = threading.Lock()
        node.create_subscription(String, '/drone/px4/state', self._on_px4, 10)
        self.reader = KeyReader(self._on_key)

    def start(self):
        if self.reader.start():
            say(HELP)
            return True
        return False

    def _on_px4(self, msg):
        try:
            self.px4 = json.loads(msg.data)
        except ValueError:
            pass

    def _on_key(self, key):
        if key == 'r':
            self._reset()
        elif key == 'k':
            self._kill()
        elif key == 'i':
            self._info()
        elif key in ('h', '?'):
            say(HELP)

    # -- r --
    def _reset(self):
        if not self.busy.acquire(blocking=False):
            say('[RESET] a reset is already running')
            return
        if not self.reset_cli.service_is_ready():
            self.busy.release()
            say('[RESET] /sim/reset is not up yet (the scene node starts after Gazebo)')
            return
        if self.stop_cli.service_is_ready():          # the policy node runs: end its episode first
            self.stop_cli.call_async(Trigger.Request()).add_done_callback(self._after_stop)
        else:
            self._call_reset()

    def _after_stop(self, fut):
        res = fut.result()
        if res is not None and res.success:
            say('[RESET] policy episode stopped')
            time.sleep(0.1)                              # its next tick ends the episode
        self._call_reset()

    def _call_reset(self):
        say('[RESET] resetting (arm to the start pose, drone flown to a new position; about 25 s with PX4) ...')
        self.t_reset = time.monotonic()
        self.reset_cli.call_async(Trigger.Request()).add_done_callback(self._after_reset)

    def _after_reset(self, fut):
        try:
            res = fut.result()
            info = {}
            try:
                info = json.loads(res.message)
            except (ValueError, TypeError):
                pass
            if res.success:
                self.last_reset = info
                say(f'[RESET] done in {time.monotonic() - self.t_reset:.0f} s: ' + self._reset_line(info)
                    + '  -> policy terminal: s to start')
            else:
                say(f'[RESET] failed: {info.get("error", res.message)}')
        finally:
            self.busy.release()

    @staticmethod
    def _reset_line(info):
        if not info.get('drone_target'):
            return 'no drone'
        grp = f' (group {info["drone_group"]})' if info.get('drone_group') else ''
        return (f'drone {info["drone_target"]}{grp}, grasp point {info.get("drone_grasp_base")} in the arm base, '
                f'yaw {info.get("drone_yaw_offset_deg")} deg, motion {info.get("drone_motion")}')

    # -- k --
    def _kill(self):
        if not self.kill_cli.service_is_ready():
            say('[KILL] /sim/drone_kill is not up')
            return
        say('[KILL] drone motors off ...')

        def done(fut):
            res = fut.result()
            info = {}
            try:
                info = json.loads(res.message)
            except (ValueError, TypeError):
                pass
            say('[KILL] drone motors off' + (f' (sim t {info["sim_time"]:.2f} s)' if 'sim_time' in info else '')
                if res.success else f'[KILL] not done: {info.get("error", res.message)}')
        self.kill_cli.call_async(Trigger.Request()).add_done_callback(done)

    # -- i --
    def _info(self):
        lines = ['[STATE]']
        lines.append('  last reset: ' + (self._reset_line(self.last_reset) if self.last_reset else 'none from this terminal'))
        p = self.px4
        if p is None:
            lines.append('  PX4: no /drone/px4/state (drone_mode fixed / none, or not up yet)')
        else:
            ref = p.get('reference') or {}
            lines.append(f'  PX4: {p.get("px4")}, mode {p.get("mode")}, armed {p.get("armed")}, landed {p.get("landed")}, '
                         f'position {p.get("true_position")}, target {p.get("target")}, '
                         f'reference {ref.get("mode")} {ref.get("preset") or ""}'.rstrip())
            rc = p.get('rc')
            if rc is not None:                           # drone_motion:=rc
                lines.append('  transmitter: ' + (
                    f'error {rc["error"]}' if rc.get('error') else
                    f'flying the drone (PX4 {p.get("mode")}), sticks {rc.get("sticks")}' if rc.get('manual') else
                    f'not handed over yet ({rc.get("why") or "centre the sticks"})'))
        lines.append('  policy node: ' + ('up' if self.stop_cli.service_is_ready() else 'not running'))
        say('\n'.join(lines))
