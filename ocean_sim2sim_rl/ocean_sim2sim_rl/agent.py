"""One drone_grasp_rl v2 policy episode on one arm, without ROS: actor input, actor, action, judge, terminations.

The Isaac env step (ManagerBasedRLEnv.step) in this order, which the caller drives with the true state:

    policy step k:   process the action a_k                          (:meth:`Agent.act`)
    4 physics steps: arm ramp + stabilization -> joint commands      (:meth:`Agent.physics_tick`, each step)
    end of step:     judge, terminations                             (:meth:`Agent.judge_step`)
                     actor input of step k+1 (the reset state after a termination)   (:meth:`Agent.observe`)

Only the actor input terms of drone_grasp_rl v2 teachers are known (:data:`TERMS`); a checkpoint with another term
fails at the start instead of feeding the policy a wrong input.

Image student runs (:mod:`.student_policy`): the same teacher terms (the ``policy`` group of the run), plus the
student's groups built from them, the base channels and the wrist RGB-D image (:mod:`.student_inputs`); the network
keeps a recurrent state (GRU, or the past frame tokens) over the episode.
"""
import math

import torch

from . import measure, rot, student_inputs
from .control import GripperClose, TcpIncrement
from .episode import APPROACH, HOLDING, SUCCESS, Judge, State, Terminations, drone_truth

JUDGES = ('train', 'eval')
EVAL_STALL_SPEED = 1000.0    # [rad/s] drone_grasp_rl evaluation override of the judge's stall_speed (stall condition off)

TERMS = {
    'arm_joint_pos': 6, 'arm_joint_vel': 6, 'gripper_pos': 1, 'gripper_closing': 1, 'tcp_pos': 3, 'tcp_target': 3,
    'drone': 13, 'base': 14, 'actions': 4, 'phase': 3, 'gripper_yaw': 2,
}
TERM_FUNCS = {
    'arm_joint_pos': 'isaaclab.envs.mdp.observations:joint_pos',
    'arm_joint_vel': 'isaaclab.envs.mdp.observations:joint_vel',
    'gripper_pos': 'isaaclab.envs.mdp.observations:joint_pos',
    'gripper_closing': 'drone_grasp_rl.tasks.grasp_v2.mdp.observations:gripper_closing',
    'tcp_pos': 'drone_grasp_rl.tasks.grasp_v2.mdp.observations:tcp_pos_b',
    'tcp_target': 'drone_grasp_rl.tasks.grasp_v2.mdp.observations:tcp_target_b',
    'drone': 'drone_grasp_rl.tasks.grasp_v2.mdp.sensors:drone_estimate',
    'base': 'drone_grasp_rl.tasks.grasp_v2.mdp.sensors:base_measurement',
    'actions': 'isaaclab.envs.mdp.observations:last_action',
    'phase': 'drone_grasp_rl.tasks.grasp_v2.mdp.observations:judge_phase',
    'gripper_yaw': 'drone_grasp_rl.tasks.grasp_v2.mdp.observations:gripper_yaw_error',
}
BASE_LEVELS = measure.BaseMeasurement.LEVELS
DRONE_SOURCES = ('model', 'aruco')


class Agent:
    def __init__(self, checkpoint, urdf, base_level='L2', drone_source='model', seed=0, base_params=None,
                 drone_params=None, shadow_aruco=False):
        """``base_params`` / ``drone_params``: overrides of the run's measurement parameters (checks only).
        ``shadow_aruco``: with the model drone source, also run the ArUco estimate on the detections given to
        :meth:`observe` (not fed to the actor; ``shadow_out``), to compare both on the same trajectory."""
        if base_level not in BASE_LEVELS:
            raise ValueError(f'base_level must be one of {BASE_LEVELS}: {base_level}')
        if drone_source not in DRONE_SOURCES:
            raise ValueError(f'drone_source must be one of {DRONE_SOURCES}: {drone_source}')
        ck = self.ck = checkpoint
        self.terms = ck.policy_terms()
        names = [k for k, _ in self.terms]
        for k, v in self.terms:
            if k not in TERMS:
                raise ValueError(f'actor input term {k} ({v.get("func")}) is not supported by ocean_sim2sim_rl')
            if v['func'] != TERM_FUNCS[k]:
                raise ValueError(f'actor input term {k}: function {v["func"]}, expected {TERM_FUNCS[k]}')
            if v.get('delay_max_lag', 0):
                raise ValueError(f'actor input term {k}: observation delay not supported')
        size = sum(TERMS[k] for k in names)
        if ck.kind == 'teacher' and size != ck.actor.num_obs:
            raise ValueError(f'actor input terms {names} give {size} values, the actor takes {ck.actor.num_obs}')
        self.term_names = names
        params = dict(self.terms)
        self.physics_dt, self.step_dt = ck.physics_dt, ck.step_dt
        self.decimation = int(round(self.step_dt / self.physics_dt))
        arm_cfg = ck.action_cfg('arm_action')
        self.arm = TcpIncrement(arm_cfg, urdf, self.physics_dt, self.step_dt, arm_cfg['base_link'], arm_cfg['tip_link'])
        self.grip = GripperClose(ck.action_cfg('gripper_action'))
        self.base_level, self.drone_source = base_level, drone_source
        self.seed = int(seed)
        bp = dict(params['base'].get('params') or {}, **(base_params or {}))
        self.base = measure.BaseMeasurement(bp, self.step_dt, base_level, seed=self.seed * 2 + 1)
        self.arm.set_base_measurement(self.base)
        dp = dict(params['drone'].get('params') or {}, **(drone_params or {}))
        if drone_source == 'model':
            self.drone = measure.DroneEstimateModel(dp, self.step_dt, seed=self.seed * 2 + 2)
        else:
            self.drone = measure.DroneEstimateAruco(dp, self.step_dt)
        self.shadow = (measure.DroneEstimateAruco(dp, self.step_dt) if shadow_aruco and drone_source == 'model'
                       else None)
        self.shadow_out = None
        self.truth = None
        self.student = None
        if ck.kind == 'student':
            self.student = student_inputs.StudentInputs(ck.env, self.step_dt, arm_cfg['stabilize'], TERM_FUNCS,
                                                        ck.student.shapes)
        self.groups = None
        self.judge_mode = 'train'
        self.judge = Judge(ck.termination_params('grasp_success'))
        self.term = Terminations(ck, self.arm._ws_lo, self.arm._ws_hi)
        self.max_steps = int(round(ck.episode_length_s / self.step_dt))
        self.episode = -1

    # -- episode -------------------------------------------------------------------------------------------------
    @property
    def predictor_length(self):
        """Image student with a predictor: policy steps of the predictor history :meth:`reset` takes (``pred_poses``),
        else 0."""
        pred = self.student.predictor if self.student is not None else None
        return pred.history_length if pred is not None else 0

    @property
    def predictor_lag(self):
        """[s] Age of the predictor history's newest sample (future.py base_lag)."""
        pred = self.student.predictor if self.student is not None else None
        return float(pred.p['base_lag']) if pred is not None else 0.0

    def reset(self, q, gripper_angle, base_in_rest, base_past=None, seed=None, pred_poses=None, pred_imu=None):
        """New episode: measured arm joints (1, J), gripper angle, base pose in the rest frame ((1, 3), (1, 4)), the
        L2 heave / yaw history (see :class:`.measure.BaseMeasurement`). Image student: the true base poses in the rest
        frame and the IMU estimates of the last :attr:`predictor_length` policy steps for the predictor's history
        (:func:`.student_inputs.predictor_history`; None = the rest pose)."""
        self.episode += 1
        s = self.seed + 1000 * self.episode if seed is None else int(seed)
        self.base.reseed(s * 2 + 1)
        if self.drone_source == 'model':
            self.drone.reseed(s * 2 + 2)
        self.base.reset(base_past)
        self.drone.reset()
        if self.shadow is not None:
            self.shadow.reset()
        self.arm.reset(q, base_in_rest)
        self.grip.reset()
        self.judge.reset(gripper_angle)
        self.term.reset()
        if self.student is not None:
            hist = (None if pred_poses is None or self.student.predictor is None else
                    student_inputs.predictor_history(self.base, pred_poses, pred_imu))
            self.student.reset(hist)
            self.ck.student.reset()
            self.groups = None
        self.last_action = torch.zeros(1, 4)
        self.step_count = 0
        self.first = True
        self.done, self.reasons = False, []

    # -- end of a step: actor input --------------------------------------------------------------------------------
    def observe(self, s: State, base_in_rest, detections=None, now=None, base_imu=None, image=None):
        """Actor input (1, N) at the end of a step from the true state ``s`` (and the ArUco detections of the step for
        the "aruco" source). ``base_in_rest``: true base pose in the rest frame ((1, 3), (1, 4)); ``base_imu``: the IMU
        estimate for the base levels L2_imu / L2_deploy; ``image``: the image student's wrist RGB-D input (4, H, W)
        of the step (:func:`.student_inputs.rgbd_image`). The student's groups go to ``self.groups``."""
        first = self.first
        view = measure.marker_view(s.camera_pos, s.camera_quat, s.drone_pos, s.drone_quat)
        seen = bool(measure.marker_seen(view, self.drone.p)[0])
        self.truth = drone_truth(s, self.judge, seen)      # also logged with the ArUco source
        self.marker_px = float(2 * view[3][0])
        self.marker_visible = seen
        if self.drone_source == 'model':
            d = self.drone.step(self.truth, first)
            if self.shadow is not None:
                self.shadow_out = self.shadow.step(detections or [], now, first)
        else:
            d = self.drone.step(detections or [], now, first)
        w_b = rot.quat_apply_inverse(s.base_quat, s.base_ang_vel)
        b = self.base.step(base_in_rest[0], base_in_rest[1], w_b, first, imu=base_imu)
        tcp_b, _ = self.arm.tcp_pose_b(s.q)
        phase = torch.nn.functional.one_hot(torch.tensor([min(self.judge.phase, 2)]), 3).float()
        yaw_err = self.arm.yaw_error(s.q, d)
        parts = {
            'arm_joint_pos': s.q, 'arm_joint_vel': s.qd, 'gripper_pos': torch.tensor([[float(s.gripper_angle)]]),
            'gripper_closing': torch.tensor([[float(self.grip.closing)]]), 'tcp_pos': tcp_b,
            'tcp_target': self.arm.pos_target, 'drone': d, 'base': b, 'actions': self.last_action, 'phase': phase,
            'gripper_yaw': torch.stack([torch.sin(2.0 * yaw_err), torch.cos(2.0 * yaw_err)], dim=-1),
        }
        self.first = False
        self.obs = torch.cat([parts[k].float().reshape(1, -1) for k in self.term_names], dim=-1)
        self.parts = parts
        if self.student is not None:
            if image is None:
                raise ValueError('the image student needs the wrist RGB-D image of the step')
            self.groups = self.student.step(parts, student_inputs.base_channels(self.base, base_imu), image)
        return self.obs

    # -- policy step -----------------------------------------------------------------------------------------------
    def act(self, s: State, action=None):
        """Actor output for the last :meth:`observe` (or the given raw ``action`` (1, 4), checks), processed: arm
        target and IK, gripper latch. Returns (raw action (1, 4), gripper target [rad])."""
        if action is not None:
            a = torch.as_tensor(action, dtype=torch.float32).reshape(1, 4)
        elif self.student is not None:
            a = self.ck.student.step(self.groups).reshape(1, 4)
        else:
            a = self.ck.actor(self.obs)
        hubs_b = None
        if self.arm._hubs is not None:
            h = self.arm._hubs.shape[0]
            hubs_w = s.drone_pos[:, None] + rot.quat_apply(s.drone_quat[:, None].expand(-1, h, -1), self.arm._hubs[None])
            hubs_b = rot.quat_apply_inverse(s.base_quat[:, None].expand(-1, h, -1), hubs_w - s.base_pos[:, None])
        self.arm.process(a[:, :3], s.q, self.drone.out, self.grip.closing, hubs_b)
        g = self.grip.process(a[0, 3])
        self.last_action = a.clone()
        self.step_count += 1
        return a, g

    def physics_tick(self, base_in_rest):
        """One physics step: the true base pose in the rest frame now ((1, 3), (1, 4)) -> (q_cmd, qd_cmd) (1, J)."""
        if self.arm.cfg['stabilize']:
            self.arm.push_base_pose(*base_in_rest)
        return self.arm.apply()

    def judge_step(self, s: State):
        """Judge and terminations after the step's physics. Returns (done, reasons): reasons 'success', 'failed:<why>',
        the termination names or 'time_out'."""
        held = self.judge.step(s, self.grip.closing, self.step_dt)
        reasons = []
        if held:
            reasons.append('success')
        if self.judge.failed_now:
            reasons.append('failed:' + ('missed', 'timeout', 'slip', 'opened')[self.judge.fail_reason - 1])
        tcp_b, _ = self.arm.tcp_pose_b(s.q)
        reasons += self.term.step(s, self.judge, tcp_b)
        if not reasons and self.step_count >= self.max_steps:
            reasons.append('time_out')
        self.done, self.reasons = bool(reasons), reasons
        return self.done, reasons

    def set_judge(self, mode):
        """``train``: the run's judge (env.yaml, as in training); ``eval``: drone_grasp_rl's evaluation judge since
        2026-12-30 (no stall condition: ``env.terminations.grasp_success.params.stall_speed=1000.0``; the angle range
        for ``confirm_time`` confirms). Takes effect at the next :meth:`reset`."""
        if mode not in JUDGES:
            raise ValueError(f'judge must be one of {JUDGES}: {mode}')
        if mode != self.judge_mode:
            params = dict(self.ck.termination_params('grasp_success'))
            if mode == 'eval':
                params['stall_speed'] = EVAL_STALL_SPEED
            self.judge = Judge(params)
            self.judge_mode = mode

    def retry(self, gripper_angle):
        """Free run (not Isaac: there a failed close ends the episode): the gripper latch opens, the judge and the
        terminations start over; the arm, the input models and the policy's memory go on."""
        self.grip.reset()
        self.judge.reset(gripper_angle)
        self.term.reset()
        self.done, self.reasons = False, []

    @property
    def kill_drone(self):
        """The judge confirmed the grasp: the drone's motors stop. Isaac's was_killed (phase >= HOLDING) is also true
        after a failed close (FAILED), where its episode ends at the same step; here only holding / success count, so
        a miss does not drop the drone (free run goes on, and the transmitter keeps flying it)."""
        return self.judge.phase in (HOLDING, SUCCESS)

    def status(self):
        a = self.arm
        return dict(step=self.step_count, phase=self.judge.phase, dist=round(self.judge.dist, 4),
                    closing=self.grip.closing, clip=round(float(a.cartesian_clip[0]), 4),
                    ik_err=round(float(a.ik_error.reshape(-1)[0]), 4), lag=round(float(a.joint_lag[0]), 4),
                    yaw_cmd_deg=round(math.degrees(float(a.yaw_cmd[0])), 1),
                    drone_valid=bool(self.drone.valid[0]) if hasattr(self.drone, 'valid') else None)


def default_joint_pos(checkpoint, names):
    """Start pose of the run (scene.robot.init_state.joint_pos) for ``names``."""
    jp = checkpoint.env['scene']['robot']['init_state']['joint_pos']
    return [float(jp[n]) for n in names]


__all__ = ['Agent', 'State', 'TERMS', 'BASE_LEVELS', 'DRONE_SOURCES', 'APPROACH', 'default_joint_pos']
