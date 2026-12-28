# RL grasp policy (drone_grasp_rl v2) in Gazebo

`ocean_sim2sim_rl` runs a drone_grasp_rl v2 policy (Isaac Lab task `DroneGraspRl-V2-Grasp-RB10-...`, RSL-RL
checkpoint) on the Gazebo ocean scene: WAM-V + RB10 + RH-P12-RN + wrist D456, SPRY+ ArUco drone. The goal is to
evaluate the Isaac-trained policy under the Gazebo boat, arm and drone, and to tell grasp failures caused by
uncertain base measurement apart from failures of the policy itself.

Status: step 1 (offline port + parity check) and step 2 (ROS node, Gazebo wiring) done. Next: PX4 hover drone runs,
the ArUco drone input, and the evaluation matrix.

## 1. What runs where

The policy runs at 30 Hz and the arm commands at 120 Hz, as in Isaac (physics 120 Hz, decimation 4). Every piece of
the Isaac task between the actor and the joints is ported line by line. Each function names its source in
drone_grasp_rl (branch `feat/grasp-task`):

| module | Isaac source | what |
|---|---|---|
| `isaac_kinematics.py` | `tasks/grasp_v2/kinematics.py` | FK / Jacobian / DLS IK. **Copied unchanged** by `scripts/import_isaac_rl.py` |
| `policy.py` | RSL-RL `MLPModel`, run `params/env.yaml`, `agent.yaml` | actor (normalizer + MLP, deterministic mean); the run's settings |
| `control.py` | `mdp/actions.py` `TcpIncrementAction`, `GripperCloseAction` | TCP increment, workspace clip, propeller keep-out, leash, IK, joint ramp, option (a) stabilization, yaw rule layer, gripper latch |
| `measure.py` | `mdp/sensors.py` `drone_estimate`, `base_measurement`; `assets/base_imu.py` | drone estimate (13), base measurement (14): delays, noise, losses, L1 / L2, IMU high-pass heave and yaw |
| `episode.py` | `mdp/judge.py`, `mdp/terminations.py` | grasp judge (phases, confirmation from the gripper angle, hold, slip), terminations |
| `agent.py` | `ManagerBasedRLEnv.step` order | one episode: input (56) -> actor -> action -> 4 physics ticks -> judge -> next input |

The actor input terms must be exactly the known v2 terms (`agent.TERMS`), in the run's order. Any other term (for
example the `future` slot of older runs, or an image student) stops the start instead of giving the policy a wrong
input.

## 2. Inputs to compare (planned evaluation)

| base input | meaning |
|---|---|
| `L2` | AHRS tilt + gyro + IMU high-pass heave / yaw (the deployed sensor set) |
| `L1` | motion capture model: pose with delay, noise, calibration offset, losses |
| `L1_truth` | true base pose, velocity and angular velocity, no delay or noise |

| drone input | meaning |
|---|---|
| `model` | the Isaac measurement model (view, delay, noise, calibration, losses) on the Gazebo true state |
| `aruco` | ArUco detections + solvePnP in the Gazebo wrist image, with their capture times |

The 3 x 2 matrix uses the same seeds and drone positions (docs/drone_positions.md). If the policy fails with
`L1_truth`, the cause is not base uncertainty.

## 3. Checkpoints

The checkpoint is not part of this repository. Give the path of `model_<n>.pt`; the run folder must also have
`params/env.yaml` and `params/agent.yaml` (written by Isaac Lab at the start of training).

| run | task | note |
|---|---|---|
| `drone_grasp_v2_rb10/2026-12-26_08-51-55_ft_t9_cont/model_3398.pt` | Stab-Yaw-NoFuture | teacher t9 + 400 iterations. Trained without gripper occlusion (`realistic` off) |
| `v2_rvi_teacher` (on the server, to copy) | same 56 inputs, realistic view | the next one to try |

## 4. Offline parity check

`scripts/check_rl_offline.py` compares this package with drone_grasp_rl itself, without Gazebo or ROS. The
drone_grasp_rl task terms are pure torch, so `scripts/isaac_reference.py` runs them with drone_grasp_rl's own Python
on a small stand-in for the Isaac env. The Isaac Sim app is not started and drone_grasp_rl is only read.

```bash
source /opt/ros/jazzy/setup.bash && source install/setup.bash      # xacro for check 2
~/vrx_ws/.venv/bin/python src/gazebo_ocean_sim2sim/ocean_sim2sim_rl/scripts/check_rl_offline.py \
    --source ~/isaaclab_ws/drone_grasp_rl \
    --checkpoint ~/isaaclab_ws/drone_grasp_rl/logs/rsl_rl/drone_grasp_v2_rb10/2026-12-26_08-51-55_ft_t9_cont/model_3398.pt
```

The checks:

1. The copied kinematics file is unchanged.
2. The Gazebo robot description (rb10 xacro) has the same arm kinematics as the run's Isaac URDF: TCP, gripper body
   and wrist camera at 500 random joint values.
3. The actor equals RSL-RL's `MLPModel` on 2000 random inputs.
4. Whole episodes on a synthetic world (`offline_scenario.py`). A rigid base moves on sums of sines (calm, or waves
   with ±5 cm heave and ±3° roll). The drone hovers on 1 cm sines. The arm follows its commands one physics step
   late, and the gripper stops on the drone. Both sides run the same loop, and every input term, action, joint
   command, judge phase and end reason is compared. Measurement noise is off and delays are on (drone 50 ms, motion
   capture 15 ms, IMU 10 ms), so the two must agree to float precision.
   - `scripted`: the actions steer the TCP onto the grasp point and close, reaching approach -> closing -> holding ->
     success. The tolerance is 5e-4.
   - `actor`: the t9 actor in the loop. Its sensitivity grows the float rounding over the episode, so the tolerance is
     5e-4 for the first 10 steps and 2e-2 after.

Result (t9 `model_3398`, 2026-12-28): **all pass.**

| check | result |
|---|---|
| kinematics copy | same as `kinematics.py` (commit d516157) |
| Gazebo URDF vs Isaac URDF | 0.0000 mm, rotation 0, limits 0 |
| actor vs RSL-RL | max diff 1.2e-7 |
| scripted calm / waves L1 / waves L2 | success at step 99 / 99 / 98 on both sides, same phases; max diff 1.1e-4 / 3.2e-4 / 1.0e-4 (joint velocity) |
| actor calm / waves L1 / waves L2 | propeller strike at step 56 / 57 / 63 on both sides (the synthetic drone has no collision: the TCP passes the waist, 2 cm from it after the close); max diff 9.7e-5 / 9.8e-5 / 1.9e-4 in the first 10 steps |

Found by the check and fixed: the judge timers must add up in float32 as in Isaac. In float32, 15 x 1/30 s reaches
the 0.5 s confirmation time, but in float64 it falls short, so the confirmation came one step later.

Not covered yet: the random parts of the measurement models are compared line by line only, not statistically.

## 5. Running in Gazebo

The node needs the boat and drone ground truth (`ground_truth:=true`) and the 120 Hz joint stream
(`arm_command:=stream`):

```bash
# terminal 1: the scene
ros2 launch ocean_sim2sim_bringup wamv_arm.launch.py ground_truth:=true arm_command:=stream drone_motion:=static
# terminal 2 (venv active): the policy node
ros2 run ocean_sim2sim_rl rl_policy_node --ros-args -p checkpoint:=<run>/model_<n>.pt \
    -p base_level:=L2 -p drone_source:=model -p log_dir:=~/rl_runs/t9_L2
# terminal 3: per episode, reset the scene, then start
ros2 service call /sim/reset std_srvs/srv/Trigger && ros2 service call /rl/start std_srvs/srv/Trigger
```

### Clock and timing

- The 120 Hz ticks are the `/joint_state_broadcaster/joint_states` messages (240 Hz, one per physics step) whose
  stamp is a multiple of 1/120 s. Each tick waits for the boat and drone ground truth with the same stamp.
- The episode clock is the stamp. A tick without a message still advances the joint ramp, so the ramp keeps Isaac's
  timing. A policy step that falls on a missed tick runs at the next tick.
- Every 4th tick runs Isaac's step order: judge and terminations, then the actor input, the actor, and the action
  (TCP target, IK, gripper latch). Every tick runs the joint ramp and the stabilization, then sends
  `/joint_command = q_cmd + lead_time * qd_cmd`.
- `lead_time` (27.8 ms) is the time constant of the Gazebo joints. The gz_ros2_control position interface has
  proportional gain 0.15 per 240 Hz step, while Isaac's drives get the velocity target too. With the lead, the
  tracking error stays under 1° in free motion.
- Cost: 3 ms per tick on average and 11-18 ms at the 99th percentile (the policy steps). No ticks are missed. A first
  version computed the full state on every tick and took 35 ms, so most ticks were dropped. Now the forward
  kinematics of the gripper and camera run on policy steps only. The node also uses one torch thread and a
  single-threaded executor.
- The rest frame (Isaac: the platform's rest pose) is the mean position and heading of the arm base over the 5 s
  before the episode. The L2 heave / yaw high-pass starts from the real past of the base (up to 60 s kept).

Other parameters:

| parameter | default | meaning |
|---|---|---|
| `seed` | 0 | measurement draws per episode: seed + 1000 x episode |
| `kill_drone` | true | `/sim/drone_kill` when the judge confirms the grasp (Isaac: thrust cut) |
| `test_action` | '' | plumbing checks instead of the actor: `zero` (arm still, gripper open) or `scripted` (steer onto the true grasp point, close) |
| `log_dir` | '' | `episodes.jsonl` (one result per episode) and `episode_<n>_seed<s>.pt` (per policy step: input, action, joints, commands, phase, distance, poses) |

`/rl/start` is refused when there is no ground truth, the protective stop is on, the base history is shorter than
5 s, or another node publishes `/joint_command`. ROS 2 delivers a service request to every server of the name, so two
policy nodes would both start.

### First Gazebo runs (calm water, `drone_mode:=fixed`, t9 `model_3398`, L2 + model drone input, group A)

| run | result |
|---|---|
| `test_action:=zero`, 2 episodes | time out as expected. Tracking error up to 0.36° and 0.15° (the yaw rule turns the wrist), 0 and 1 missed ticks |
| `test_action:=scripted`, 3 episodes | 1 success: close at 0.57 s, confirmed at 2.47 s (angle 0.599 rad), held 1 s, slip 0.7 mm. 1 propeller strike and 1 drone collision (the scripted path ignores the propellers and the yaw) |
| policy, 6 episodes | 0 successes: 3 closing timeouts, 1 slip, 1 protective stop, 1 time out without approach |

The policy's approach is good: in 5 of the 6 episodes the TCP came within 2-6 mm of the grasp point before the
close. The failures come from the fixed drone. `drone_mode:=fixed` welds the drone to a world anchor, so while the
fingers close on the waist, the arm's small corrections (±5 mm per step) push against an immovable body. The fingers
are pushed open again (0.5 -> 0.04 rad in one episode), and the arm's tracking error rises to 4.5° (the protective
stop is at 5°). In Isaac the drone hovers on a controller and gives way. The slip failure is the same effect: at the
kill the drone drops 1.2 cm in the closed fingers. **Policy runs therefore use the PX4 hover drone
(`drone_motion:=static`). `drone_mode:=fixed` is for plumbing checks only.**
