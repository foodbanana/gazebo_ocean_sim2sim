# RL grasp policy (drone_grasp_rl v2) in Gazebo

`ocean_sim2sim_rl` runs a drone_grasp_rl v2 policy (Isaac Lab task `DroneGraspRl-V2-Grasp-RB10-...`, RSL-RL
checkpoint) on the Gazebo ocean scene: WAM-V + RB10 + RH-P12-RN + wrist D456, SPRY+ ArUco drone. The goal is to
evaluate the Isaac-trained policy under the Gazebo boat, arm and drone, and to tell grasp failures caused by
uncertain base measurement apart from failures of the policy itself.

Status: offline port + parity check, ROS node and Gazebo wiring, and the ArUco drone input are done. The 3 x 2 matrix
(base L2 / L1 / L1_truth x drone model / ArUco) is run for group A in calm water and at wave gain 0.3 (sections 7, 8).
Drone hover sway (Isaac C1-C3 presets, section 9) and the start positions outside the training box (groups B-D,
section 10) are run too, and the L2 base input from the Gazebo IMU sensor (`L2_imu`, `L2_deploy`, section 11). The
realistic-view teacher `v2_rvi_teacher` (section 13) and the image student `v2_rvii_augmd` (wrist RGB-D, section 14)
run as well.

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
example the `future` slot of older teachers) stops the start instead of giving the policy a wrong input. Image
students (drone_grasp_rl `StudentModel`, `FrameAttentionModel`, `CnnGruModel`) have their own modules
(`student_policy.py`, `student_inputs.py`, section 14).

## 2. Inputs compared

| base input | meaning |
|---|---|
| `L2` | AHRS tilt + gyro + IMU high-pass heave / yaw (the deployed sensor set) |
| `L1` | motion capture model: pose with delay, noise, calibration offset, losses |
| `L1_truth` | true base pose, velocity and angular velocity, no delay or noise |
| `L2_imu` | as `L2`, but heave, heave velocity, yaw and angular velocity from the Gazebo IMU sensor `/base/imu` (`base_imu.py`); tilt still the Isaac AHRS model on the true attitude (section 11) |
| `L2_deploy` | as `L2_imu`, and the tilt (input and stabilization) from the IMU too (complementary filter): no ground truth, the same code can run on the real robot |

| drone input | meaning |
|---|---|
| `model` | the Isaac measurement model (view, delay, noise, calibration, losses) on the Gazebo true state |
| `aruco` | ArUco detections + solvePnP in the Gazebo wrist image, with their capture times (`aruco.py`, section 8) |

The 3 x 2 matrix uses the same seeds and drone positions (docs/drone_positions.md). If the policy fails with
`L1_truth`, the cause is not base uncertainty.

## 3. Checkpoints

The checkpoint is not part of this repository. Give the path of `model_<n>.pt`; the run folder must also have
`params/env.yaml` and `params/agent.yaml` (written by Isaac Lab at the start of training).

| run | task | note |
|---|---|---|
| `drone_grasp_v2_rb10/2026-12-26_08-51-55_ft_t9_cont/model_3398.pt` | Stab-Yaw-NoFuture | teacher t9 + 400 iterations. Trained without gripper occlusion (`realistic` off) |
| `server_copies/v2_rvi_teacher/model_2999.pt` | Stab-Yaw-NoFuture | teacher trained with the realistic view (`realistic: all`: finger occlusion, detection table); otherwise the same settings as t9 (env.yaml diff: only `realistic`, `num_envs`, paths). Section 13 |
| `server_copies/v2_rvii_augmd/model_1499.pt` | Stab-Yaw-StudentF-NoFutTeacher-Aruco | image student (distillation, `StudentModel`): wrist RGB-D 128 x 96, predictor slot, grasp candidate tokens, GRU. Needs `student_camera:=true`. Section 14 |
| `server_copies/v2_rvi_augmd/model_1499.pt` | Stab-Yaw-StudentF-NoFutTeacher-Aruco | the same student method distilled from `v2_rvi_teacher` (`realistic: all` for the teacher too; env.yaml diff: only `realistic`). Section 14 |
| `server_copies/v2_s2rm9_augmd/model_1499.pt`, `v2_s2rm9_md/model_1499.pt` | Stab-Yaw-StudentF-NoFutTeacher | the Ours-C student from t9 before the realistic view, with / without the image augmentation. Section 14 |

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
(`arm_command:=stream`). Both terminals need the venv (README: `source /opt/ros/jazzy/setup.bash && source
~/vrx_ws/.venv/bin/activate && source ~/vrx_ws/install/setup.bash`): without it the scene's PX4 bridge cannot import
`pymavlink` and exits at once (no PX4 drone, no transmitter).

```bash
# terminal 1 (venv active): the scene
ros2 launch ocean_sim2sim_bringup wamv_arm.launch.py ground_truth:=true arm_command:=stream drone_motion:=static
# terminal 2 (venv active): the policy node
ros2 run ocean_sim2sim_rl rl_policy_node --ros-args -p checkpoint:=<run>/model_<n>.pt \
    -p base_level:=L2 -p drone_source:=model -p log_dir:=~/rl_runs/t9_L2
# then per episode: key r in terminal 1 (reset), key s in terminal 2 (start the policy), wait for the result line
```

The policy waits after a reset until it is started, for as long as you like (the boat moves on the waves, the drone
hovers); the rest frame, the hover target and the IMU estimate are taken when it starts.

**Keys** (no Enter; the Korean keyboard layout works too, as in `record_toggle.py`). Each terminal has the keys of its
role:

| terminal | key | action |
|---|---|---|
| 1 scene (`wamv_arm.launch.py`) | `r` | reset: arm to the start pose, drone flown to a new position, protective stop cleared. A running policy episode is stopped first (`/rl/stop`) |
| | `k` | drone motors off (`/sim/drone_kill`) |
| | `i` | scene state: last reset (drone group, point, yaw), PX4 (mode, armed, position, target), policy node up |
| | `h` | help |
| 2 policy (`rl_policy_node`) | `s` | start the policy (refused with the reason, e.g. when the arm is not at the start pose: reset first) |
| | `x` | stop it (the arm stays where it is) |
| | `b` | base input for the next start: L2 -> L1 -> L1_truth -> L2_imu -> L2_deploy |
| | `m` | drone input for the next start: model / aruco |
| | `f` | free run for the next start: rc (on while the transmitter flies the drone) / on / off (section "Flying the drone with the transmitter") |
| | `i` | state: checkpoint, next inputs, episode, arm at the start pose, IMU estimate, ArUco detector, last result |
| | `h` | help |

Terminal 2 prints a result line at the end of each episode. Terminal 1's keys are read by the launch process (its
children get no keyboard) with the launch's own ROS node; `keys:=false` turns them off. The node's keys:
`-p keys:=false`. Without a keyboard (background runs, `rl_eval`) there are no keys. If a crash leaves a terminal
without echo, type `stty sane`.

### Camera panels in the GUI (`wrist_views`)

With the GUI the launch docks two more image panels (`wrist_views:=false` = off):

- **Wrist camera**: the wrist color image as the sensor gives it (Gazebo topic `/cam/wrist/color/image_raw`).
- **Policy view**: `rl_policy_node` publishes `/rl/wrist_view` (ROS, bridged to the GUI): the same image with the ArUco
  marker outline (green = pose found, red = corners only) and axes, the grasp point computed from the marker (yellow),
  the TCP (cyan), and lines: policy waiting / running with the phase, the drone input of the policy (ArUco from this
  camera, or the model), marker detected (depth, grasp point distance) or not (time since the last detection), the true
  distance to the grasp point (judge only). Empty while no policy node runs. Drawn only while something subscribes,
  at most `wrist_view_rate` (15 Hz wall, 0 = off), `wrist_view_width` 640 px. Also `ros2 run rqt_image_view rqt_image_view /rl/wrist_view`.

What it shows (rvi_teacher, calm water): at the start the marker is found; about 4 cm before the grasp point the
gripper hides the lower part of the marker and detection stops, the policy moves on the last detection (0.1-0.4 s old)
and closes.

### Flying the drone with the transmitter (`drone_motion:=rc`)

The same two terminals and keys; only the drone is flown by the Radiolink transmitter (receiver -> Pico -> USB, read
by the scene in terminal 1, `docs/teleop.md`) instead of a scripted motion:

```bash
# terminal 1 (venv active; the Pico is found automatically; rc_port:=/dev/ttyACM0 to give it)
ros2 launch ocean_sim2sim_bringup wamv_arm.launch.py ground_truth:=true arm_command:=stream drone_motion:=rc
# terminal 2: as above
```

- `r`: the arm goes to the start pose and the drone starts in the air in front of it (a drawn position, as in the
  other modes). It is handed over to the transmitter once the sticks are centred (PX4 Position mode: a stick = a speed,
  full stick 0.5 m/s / 60 deg/s; released = PX4 holds the position).
- Fly the drone where you want it, then `s` in terminal 2. Terminal 2 prints the grasp point in the arm base and
  whether it is inside the training box (Isaac `GRASP_REGION`, x 0.45-0.65, y -0.20-0.20, z 0.70-0.80 m, node
  parameter `train_box`); outside it the policy starts anyway, with the warning.
- `i` in terminal 1 shows the transmitter (flying the drone / not handed over and why, sticks).
- drone_pushed: PX4's own setpoint (POSITION_TARGET_LOCAL_NED, requested at 50 Hz; `px4_setpoint.point` of
  `/drone/px4/state`: its position, or while a stick is pushed its speed carried on from the last point) plus the
  drone's offset from it at its last step without contact (`push_reference` contact; result
  `drone_reference: px4_transmitter`). Measured with a fake Pico (stick steps 0.3-0.6), error of this reference within
  1 s after a touch without a push: sticks released 8 mm mean / 15 mm p99; a stick moving 29 / 93 mm. PX4 Position mode
  drives the drone with an acceleration command, and the speed it reports while a stick is pushed is well below the
  drone's (0.01-0.05 vs about 0.1 m/s). So hold the sticks still for the grasp; the result says if a stick was off
  centre while the fingers closed (`sticks_moved_closing`, also printed in terminal 2).
- Fake Pico runs (calm water, sticks released, `L2_deploy`): 7/7 grasps with the model and ArUco drone inputs.

**Free run** (`free_run`, default `rc`: on whenever the transmitter flies the drone at the start; `on` / `off`; key `f`
in terminal 2). For watching, not an Isaac episode:

- Isaac's episode ends (judge success / failure, the termination terms such as `drone_lost`, `left_after_near`,
  `workspace_exit`, `drone_pushed_closing`, and the 10 s time out) do not end the episode. Each is printed when it
  starts (`[FREE] 3.43 s: failed:missed (Isaac ends the episode here) -> ...`), and the policy goes on until `x`
  (terminal 2) or `r` (terminal 1).
- After a failed close (`missed`, close `timeout`, `opened`, `slip` before the motors stopped) the gripper opens
  again, the judge starts over and the policy may close again once the fingers are open (0.05 rad). The arm, the
  input models and the policy's memory go on (the policy never sees the failed phase).
- A confirmed grasp stops the drone's motors as always (`kill_drone`); then `r` brings the next drone.
- The protective stop and a missing student camera frame still end the episode.
- The result (`/rl/episode`, `episodes.jsonl`) has `free_run`: Isaac's own end (`isaac_end`: time and reasons, also
  what `success` is computed from), the successes, the failed closes and the events. The policy has no time input
  (`time_left` is a critic term), so running past 10 s gives it no input it did not see in training.
- Checked with a fake Pico (`v2_rvii_augmd`, `L2_deploy` + ArUco, calm water, 2026-12-30): throttle stick full up
  for 1.5 s as the fingers start closing -> `failed:missed` at 2.8 s (motors stay on), the gripper opens, throttle
  full down for 1.5 s brings the drone back -> the policy closes again at 6.9 s (`propeller_strike` and
  `drone_pushed_closing` printed on the way) -> `success` at 9.6 s, motors off, `time_out` printed at 10 s, the
  policy ran on until stopped at 21.6 s. With `free_run:=off` the same transmitter flight ends at Isaac's first end
  as before (`success` at 4.0 s). The drone dropped onto the arm by `k` while the fingers close ends a free run with
  the protective stop, as designed.

Without keys (scripts), the same through the services:

```bash
ros2 service call /sim/reset std_srvs/srv/Trigger && ros2 service call /rl/start std_srvs/srv/Trigger
ros2 service call /rl/stop std_srvs/srv/Trigger          # stop a running episode
ros2 service call /sim/drone_kill std_srvs/srv/Trigger   # drone motors off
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
| `episode_seed` | -1 | >= 0: the measurement seed of the next episodes instead (`rl_eval` sets it per placement) |
| `base_level`, `drone_source` | L2, model | read again at each `/rl/start`: a change rebuilds the input models, no restart needed |
| `kill_drone` | true | `/sim/drone_kill` when the judge confirms the grasp (Isaac: thrust cut). Isaac's `was_killed` (phase >= holding) is also true after a failed close, where its episode ends at that step; here a miss does not stop the motors |
| `free_run` | rc | `rc` / `on` / `off`: episode ends noted only, gripper opened again after a failed close (section 5, transmitter) |
| `judge` | train | grasp judge, read at each `/rl/start`: `train` = the run's (env.yaml, as in training: confirmed when the fingers stop, below `stall_speed` 0.05 rad/s, inside the angle range for 0.5 s); `eval` = drone_grasp_rl's evaluation judge since 2026-12-30 (`stall_speed=1000.0`: 0.5 s inside the angle range confirms; section 14) |
| `test_action` | '' | plumbing checks instead of the actor: `zero` (arm still, gripper open) or `scripted` (steer onto the true grasp point, close) |
| `aruco_shadow` | true | with `drone_source:=model`, also run the ArUco estimate and log it (not fed to the actor) |
| `image_topic`, `camera_info_topic` | `/cam/wrist/color/image_raw`, `.../camera_info` | wrist color image for the ArUco input |
| `drone_model` | `spry_plus_aruco` | drone model whose SDF gives the marker frame (`aruco_0_frame`) |
| `imu_topic`, `imu_link` | `/base/imu`, `wamv/imu_wamv_link` | boat IMU for `L2_imu` / `L2_deploy`; the link's pose in the arm base comes from the URDF |
| `imu_kp`, `imu_ki` | 0.5, 0.0625 | tilt filter gains (accelerometer pull [1/s], gyro bias learning); `/rl/start` waits until the estimate has run 40 s |
| `keys` | true | keys in this terminal (above); only with a keyboard |
| `wrist_view_rate`, `wrist_view_width` | 15, 640 | policy view `/rl/wrist_view` for the GUI panel: max rate [Hz wall] (0 = off; drawn only while subscribed), width [px] |
| `push_reference` | model | drone_pushed reference: `model` (PX4 response model + offset at the first touch), `contact`, `target` (the PX4 setpoint, Isaac literal); section 12 |
| `train_box` | [0.45, -0.20, 0.70, 0.65, 0.20, 0.80] | grasp point box of the training resets (arm base, lo xyz + hi xyz); printed at the start |
| `start_pose_tolerance_deg` | 3 | `/rl/start` (key s) is refused when an arm joint is farther than this from the run's start pose |
| `log_dir` | '' | `episodes.jsonl` (one result per episode) and `episode_<n>_<base>_<drone>_seed<s>.pt` (per policy step: input, action, joints, commands, phase, distance, poses) |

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

## 6. Evaluation matrix (`rl_eval`)

`rl_eval` repeats each drone placement for every input condition, with the same measurement seed. For placement i it
sets the scene's `seed` and `draw_index` = i, so `/sim/reset` draws the same grasp point, jitter and yaw again
([`scene.md`](scene.md)). It sets the node's `base_level`, `drone_source` and `episode_seed` = seed + i, then resets,
waits `--settle`, and starts. The conditions run interleaved per placement, so a slow drift of the scene affects all
of them alike.

```bash
# scene + rl_policy_node as in 5, then:
ros2 run ocean_sim2sim_rl rl_eval --n 10 --conditions L2:model,L1:model,L1_truth:model --groups A \
    --scene-seed 0 --seed 0 --out ~/rl_runs/t9_calm_A.jsonl
```

It writes one JSON line per episode (node result + condition + reset answer) and prints a table of successes and
failure reasons per condition at the end. `--points x45_y+00_z70,...` uses named points instead of a group box.
With several groups (`--groups A,B,C,D`) placement i draws from group i mod 4, and all conditions of a placement get the
same drone position (before 2026-12-29 the scene's own turn taking gave them different groups and points).

## 7. Results: t9 `model_3398`, group A, PX4 hover, model drone input (2026-12-28)

Scene: `drone_motion:=static` (PX4 holds the hover point), no wind, `--scene-seed 0 --seed 0`, placements 0-9 (grasp
points in the A box, yaw -85..+75°). Same 10 placements in every run.

| waves | L2 | L1 | L1_truth |
|---|---|---|---|
| calm (`wave_gain:=0`) | 10/10 | 10/10 | 10/10 |
| `wave_gain:=0.15` (heave about Isaac mid) | 10/10 | 10/10 | 10/10 |
| `wave_gain:=0.3` (heave about Isaac big) | 10/10 | 9/10 | 10/10 |

Successful episodes take 3.5-3.7 s on average. The gripper closes 4-6.5 mm (mean) from the grasp point, and the drone
slips at most 6.8 mm after the kill (limit 10 mm). The arm tracking error stays at or below 1.1°. No tick was missed,
and the 99th percentile tick time is at most 18 ms.

Wave strength for comparison (Isaac v2 `BASE_AMPLITUDE`, peak of the summed sines, scaled by U(0.5, 1)):

| Isaac level | heave peak | roll / pitch peak | Gazebo gain with about the same heave ([`waves.md`](waves.md)) |
|---|---|---|---|
| small (C1) | 30 mm | 2° | 0.08 |
| mid (C2) | 60 mm | 4° | 0.16 |
| big (C3, C4) | 100 mm | 6° | 0.3 |

At the same heave the boat tilts about 4x less than the Isaac platform: gain 0.3 has 1.1° pitch peak.

Base input error against the ground truth at `wave_gain:=0.3` (`scripts/base_input_error.py`, every policy step,
rms / max):

| base input | gravity [°] | yaw [°] | x, y [mm] | heave [mm] | vertical velocity [mm/s] |
|---|---|---|---|---|---|
| L2 | 0.41 / 1.20 | 0.07 / 0.21 | (none: heave only) | 28.9 / 80.6 | 34.9 / 96.7 |
| L1 | 0.32 / 0.80 | 0.22 / 0.62 | 2.9 / 7.3 | 2.2 / 12.9 | 34.8 / 239 |
| L1_truth | 0 | 0 | 0 | 0 | 0 |

The true heave was 41-48 mm rms. L2 recovers only part of it, because the L2 heave is a high-pass of the IMU, and the
5 s waves are at the low edge of Isaac's 0.2-1.5 Hz band. All 10 L2 episodes still succeeded. The policy steers on
the drone estimate relative to the TCP, which contains the base motion already.

The one failure (placement 1, L1, `drone_pushed_closing`) is not a base input error: the L1 heave error was under
1.5 mm at the time. The boat was rising at about 130 mm/s. The TCP passed the grasp point (3 mm, then 18 mm), and the
policy closed 18-25 mm away, so the closing fingers pushed the drone. Each condition starts at a different sim time
and so meets a different wave phase. One failure in 30 therefore does not separate L1 from L1_truth; a difference
between base inputs would need many more episodes or the same wave phase per placement.

**Conclusion for t9 with the model drone input:** in group A, up to Isaac-big heave, the base input (L2, L1, L1_truth)
makes no measurable difference: 89 of 90 grasps succeeded. The open questions are the real camera drone input (ArUco)
and the placements outside the training box (groups B-D).

## 8. ArUco drone input (`drone_source:=aruco`)

### How it works

`ocean_sim2sim_rl/aruco.py`, used by `rl_policy_node`. No ground truth goes into the policy input:

1. Every wrist color image (`/cam/wrist/color/image_raw`, about 30 Hz, stamped with the physics step it shows):
   OpenCV ArUco detector (`DICT_4X4_50`, default parameters) finds marker id 0.
2. `solvePnP` (`SOLVEPNP_IPPE`) with the black corner rectangle of the bent sticker, 29.67 x 30.00 mm
   ([`spry_plus.md`](spry_plus.md)), and the intrinsics of `camera_info`. This gives the marker pose in the camera.
3. The joint angles of the image's stamp give the camera optical frame (`wrist_camera_color_optical_frame`) and the
   TCP in the arm base frame (URDF forward kinematics). Marker in the body = `aruco_0_frame` of the drone SDF.
4. e^B = grasp point (`grasp_offset` of the run) - TCP, e^T, drone yaw: as Isaac's `drone_estimate` defines them.
5. A detection reaches the first policy step after it was processed (sim time; median latency 4-8 ms, 1-2 ms of it
   processing). The 13 values: newest detection (valid 1, age), the last values held when none came (age grows),
   rate = least-squares slope over the last 0.1 s (`measure.DroneEstimateAruco`).

With `drone_source:=model` the same pipeline runs alongside (`aruco_shadow`). Each episode log keeps every image:
detection, ArUco measurement, the true e^B and yaw at the capture time, and Isaac's view test.
`scripts/drone_input_report.py` makes the tables below.

### Detection against the truth (calm water, 43 episodes, images before the close)

| marker depth | images | Isaac view test passed | ArUco detected | e^B error when detected (median / p90) |
|---|---|---|---|---|
| 0.22-0.30 m | 345 | 98 % | 97 % | 8.0 / 11.5 mm |
| 0.17-0.22 m | 238 | 96 % | 95 % | 4.1 / 5.9 mm |
| 0.13-0.17 m | 173 | 100 % | 78 % | 2.4 / 3.7 mm |
| 0.10-0.13 m | 108 | 100 % | **23 %** | 1.8 / 2.6 mm |
| < 0.10 m | 22 | 50 % | **0 %** | - |

The detections are accurate. But in the last centimeters of the approach the marker moves to the lower part of the
image, behind the gripper fingers, and the detector loses it. Isaac's view test (t9: `realistic` off) has no finger
occlusion, so it calls the marker visible down to the camera's minimum depth.

In the policy input, per policy step before the close (from the first valid measurement), the ArUco input differs
from the true e^B by 10-14 mm (median) when fresh and by 20-29 mm when held. The model input differs by 25 mm when
fresh: Isaac's measurement model has a 62 ms delay, the camera pipeline 4-8 ms plus up to one frame.

### Matrix results (t9 `model_3398`, group A, placements 0-9, PX4 hover, same placements and seeds)

| waves | drone input | L2 | L1 | L1_truth |
|---|---|---|---|---|
| calm | model | 10/10 | 10/10 | 10/10 |
| calm | ArUco | 7/10 | 9/10 | 7/10 |
| gain 0.3 | model | 10/10 | 9/10 | 10/10 |
| gain 0.3 | ArUco | 6/10 | 6/10 | 7/10 |

ArUco failures: 15 `drone_pushed_closing`, 2 `failed:slip`, 1 `drone_collision`. The gripper starts to close 2-4 cm
from the grasp point (mean 25-32 mm; with the model input 8 mm), and the closing fingers push the drone away.

Why it closes early (calm water logs): in 32 of 34 ArUco episodes the detections stopped before the close, at a true
TCP distance of 34 mm (median), and the policy started to close right after (27 mm, median). With the model input the
estimate never stopped before the close. In training the marker disappears only at the grasp point (below the view
depth). The policy has learned "the marker is gone, so I am there", and closes when the fingers hide the marker.

**Conclusion:** the base input makes no consistent difference with either drone input. What the policy lacks is the
drone input of the real camera: the fingers hide the marker 3-4 cm before the grasp point, which t9 never saw in
training. The realistic-view checkpoint `v2_rvi_teacher` (finger occlusion in the view test) addresses exactly
this and runs on the same matrix when it is available.

## 9. Drone hover sway (`drone_motion:=hover`)

Isaac v2 moves the drone's hover target per curriculum level (`curriculum.HOVER_PRESET`: C0 static, C1 small,
C2 mid, C3 / C4 big). The Gazebo presets (`ocean_sim2sim_drone/config/drone_px4.yaml` `hover_presets`) have the same
values. Both come from the data collection repo's `drone_iris.yaml`:

| preset | amplitude x, y, z | sine frequencies |
|---|---|---|
| small | 20, 20, 10 mm | 0.2-0.5 Hz |
| mid | 30, 30, 15 mm | 0.05-0.3 Hz |
| big | 50, 50, 20 mm | 0.05-0.3 Hz |

Two changes for this:

- `drone_pushed_closing` measures the drone against its **current hover target**, as Isaac does (`reference_pos_w`),
  not against its start position: `rl_policy_node` takes the PX4 position setpoint (`target` of `/drone/px4/state`,
  10 Hz) and interpolates it to the policy step (result key `drone_reference`: `px4`, or `start` without PX4).
- The scene reads `hover_preset` at every reset, so `rl_eval --hover-preset small|mid|big` switches it without a
  relaunch.

The sway is slow: with big, the drone moved about 6 mm in the 0.6 s before the close.

Results (t9, group A placements 0-9, calm water, base L1, same placements and seeds; static = section 7/8):

| hover | model drone input | ArUco drone input |
|---|---|---|
| static | 10/10 | 9/10 |
| small | 9/10 | 7/10 |
| mid | 9/10 | 6/10 |
| big | 10/10 | 4/10 |

Model input failures: one `drone_collision` (small) and one `failed:timeout` (mid: closed 13 mm off, not confirmed
within 3.5 s). ArUco failures: mostly `drone_pushed_closing` again (10 of 13), with the close starting 16-49 mm from
the grasp point. The more the drone sways, the worse the ArUco input does. After the fingers hide the marker, the
held estimate is stale, and a moving drone makes it more wrong.

## 10. Start positions outside the training box (groups B-D)

The points of `docs/drone_positions.md` (B 14, C 6, D 9), each once with the model and once with the ArUco drone input
(t9, base L1, calm water, `drone_motion:=static`, yaw from the scene seed):

```bash
ros2 run ocean_sim2sim_rl rl_eval --n 29 --points x55_y+00_z85,...,x110_y+00_z75 --conditions L1:model,L1:aruco
```

| group | points | model drone input | ArUco drone input |
|---|---|---|---|
| B: outside the box, reachable, seen at the start | 14 (5-22 cm from the box) | **14/14** | 7/14 (5 `drone_pushed_closing`, 1 `failed:missed`, 1 `failed:opened`) |
| C: above the filter box (TCP limit z 1.00) | 6 (z 1.05-1.08) | 0/6 | 0/6 |
| D: not seen at the start | 9 | 4/9 (5/9 without the tag collision) | 3/9 |

- **B**: the policy generalizes to 22 cm outside its training box with the model input. The ArUco failures are the same
  early close as in group A (section 8).
- **C** (cannot succeed: the filter stops the TCP at z 1.00, 5-8 cm under the grasp point): the TCP rises to the filter
  ceiling and stays there. Then the policy either waits until the time-out (model 3, ArUco 2) or closes on nothing
  55-63 mm from the grasp point (`failed:missed`, model 3, ArUco 3; ArUco 1 pushed the drone). It does not know the
  filter blocks it.
- **D**, by point:
  - the four near points inside the filter box (`x70_y+00_z80`, `x75_y+00_z90`, `x55_y±30_z75`): model 4/4, ArUco 3/4
    (1 pushed). The policy's first move (up) brings the marker into view, first ArUco detection 0.5-1.1 s after the
    start.
  - `x80_y+00_z75` (both inputs) and `x95_y+00_z75` (model): **protective stop: the wrist (link5 / link6) hits the
    AprilTag plate** on the bow (`apriltag_xyz` 0.90, 0, 1.70 in `wamv/base_link` = 0.90, 0, 0.40 in the arm base:
    0.25 m plate, 0.40 m stand), 1.0-2.0 kN of `env_N` contact (checked by replaying `x80` with `/sim/robot_contacts`).
    The plate lies inside the filter box (bottom front corner). Isaac v2 has no tag, so the policy never learned to
    avoid it. The TCP went down to z 0.47-0.60, under the start pose. **Since then the tag has no collision by default**
    (`apriltag_collision`, docs/apriltag.md; it is still seen by the drone camera). Re-run without it: `x80` model
    success (5.0 s), ArUco time-out; `x95` (outside the filter box, x > 0.90) time-out with both. No protective stop, so
    group D becomes 5/9 (model) and 3/9 (ArUco).
  - `x55_y±60_z75`, `x110_y+00_z75` and `x95_y+00_z75` with ArUco: time-out. Without a measurement the TCP does not
    search; it drifts down to the filter floor (z 0.40, near x 0.67, y -0.3).

A side observation (all groups, also A): after the fingers stop on the drone, during the 1 s confirmation, the policy
pulls the gripped drone to the filter corner (0.30, +0.45, 1.00), 20-40 cm in about 1 s.

## 11. L2 base input from the Gazebo IMU sensor (`L2_imu`, `L2_deploy`)

`L2` applies the Isaac sensor models to the Gazebo ground truth. The two new levels take the boat IMU instead
(`/base/imu`: VRX IMU sensor, 100 Hz, Gazebo noise and bias, at (-0.15, 0, 0) from the arm base, same axes), one part
at a time, so a change in the result points at one part:

| | heave, heave velocity, yaw, angular velocity | tilt (gravity input and the stabilization) |
|---|---|---|
| `L2` | true + Isaac filtered noise | true + Isaac AHRS model (0.2 deg bias, 0.2 deg drift, 0.05 deg noise) |
| `L2_imu` | **IMU** | true + Isaac AHRS model |
| `L2_deploy` | **IMU** | **IMU** (complementary filter) |

`ocean_sim2sim_rl/base_imu.py` (`ImuBaseEstimator`) computes them from the IMU samples only (numpy, no ROS / Gazebo /
ground truth), so the real robot can run the same class:

- tilt: complementary filter with gyro bias learning (Mahony; `kp` 0.5 1/s, `ki` 0.0625). Yaw is not referenced (only
  roll / pitch are used).
- heave and yaw: the Isaac filter (drone_grasp_rl `base_measurement` `l2_imu`): third-order high-pass at 0.05 Hz of
  the double-integrated vertical acceleration / the integrated yaw rate, as a ship's motion reference unit computes
  heave. Here it runs as the exact IIR at the IMU rate. The heave velocity is the difference per policy step, as in
  Isaac.
- the arm base's heave, not the IMU's: the tilt moves the base by `(R r)_z` relative to the IMU (same high-pass).
- the node feeds every sample up to each 120 Hz tick into the estimator. It runs all the time, so the filters are
  settled before an episode; `/rl/start` waits for 40 s of samples.

`scripts/base_imu_check.py` compares the estimate with the ground truth on a running sim (wave gain 0.3, 180 s after
60 s of settling, arm moving in episodes meanwhile):

| | true motion (rms) | estimate - true | estimate - ideal filter (perfect IMU) |
|---|---|---|---|
| heave | 48.1 mm | 35.1 mm (max 86.6) | 9.4 mm |
| yaw | 0.04 deg | 0.06 deg | 0.05 deg |
| tilt (`L2_deploy`) | roll 0.16, pitch 0.47 deg about the mean | roll 0.09, pitch 0.07 deg (gravity direction 0.12, max 0.45) | - |

- The IMU part works: against the ideal filter the heave is 9 mm off, the yaw 0.05 deg. The tilt filter is smaller
  than the Isaac AHRS model's error (gains chosen on a 300 s record: `kp` 0.1 gave 0.16 / 0.14 deg, 0.5 gave 0.06 deg;
  0.02 did not settle).
- **The heave input is 70 % off by design, not by the IMU.** The Gazebo waves at gain 0.3 have a 4.9 s period
  (spectrum peak 0.20 Hz). At 0.2 Hz the 0.05 Hz third-order high-pass leads by 42 deg (gain 0.91), so even the ideal
  filter is 33 mm rms off a 48 mm rms heave. Isaac's bench (0.31 of the heave rms at C3) used its training bands
  0.2-1.5 Hz, mostly faster. A lower cutoff does not help with this IMU: 0.03 Hz gives 24 mm, 0.02 Hz 35 mm (the
  integrated noise grows), 0.01 Hz drifts by 0.2-1 m. Sea waves of 4-10 s period make it worse.

Results (t9, group A placements 0-9, wave gain 0.3, model drone input, same placements and seeds):

| base input | success | gravity error | yaw error | heave error | heave velocity error |
|---|---|---|---|---|---|
| `L2` | 10/10 | 0.41 deg rms | 0.07 deg | 33.6 mm | 39.9 mm/s |
| `L2_imu` | 10/10 | 0.41 deg | 0.07 deg | 31.8 mm | 43.7 mm/s |
| `L2_deploy` | 9/10 | **0.19 deg** | 0.05 deg | 32.3 mm | 39.4 mm/s |

(input errors per policy step from `scripts/base_input_error.py`, true heave 45-49 mm rms). The one failure
(`L2_deploy`, placement 9) closed 5.7 mm from the grasp point. The fingers were already on the drone (angle 0.62 rad, as
in the two successes) when the arm began the pull of the confirmation (section 10) 0.1 s before the judge counted the
fingers as stopped. So the drone moved 8 cm while the judge still called it the closing stage. It is the same
borderline as the one L1 failure at gain 0.3, not a sign of a worse tilt (the tilt input was better than with `L2`).

**Conclusion:** with the Gazebo IMU instead of the Isaac sensor models, t9 grasps as well as before (29/30). The
deployable input (`L2_deploy`) needs nothing from the ground truth. Its weak part is the heave, about 70 % off on 5 s
waves; this comes from the L2 filter design (the same in Isaac), and t9 does not seem to need a better heave here.

### Both deployable inputs together (`L2_deploy` + ArUco)

The combination that needs nothing from the ground truth (base from the IMU, drone from the wrist image), as on the
real robot. Group A placements 0-9, PX4 static hover, same placements and seeds as sections 7, 8:

| waves | `L2_deploy` + ArUco | `L2_deploy` + model | ArUco with L2 / L1 / L1_truth (section 8) |
|---|---|---|---|
| calm | 6/10 (3 `drone_pushed_closing`, 1 `failed:slip`) | 10/10 | 7 / 9 / 7 of 10 |
| gain 0.3 | 8/10 (2 `drone_pushed_closing`) | 10/10 | 6 / 6 / 7 of 10 |

The deployable base input changes nothing for the ArUco input either: 14/20, inside the spread of the other base
inputs (6-9 of 10). With the model drone input it is 20/20. The ArUco drone input (finger occlusion, early close) stays
the limit for t9.

## 12. Drone following the boat (`drone_motion:=follow`) and wind

The tag-following drone (`docs/tag_follow.md`): PX4 keeps the hover point relative to the boat's AprilTag, `hold`
(still) or `sweep_y` / `sweep_x` (back and forth ±15 / ±8 cm at 0.10 m/s). t9, group A placements 0-9 (the follow drone
keeps the tag's heading: yaw 0), same placements and seeds per condition; `rl_eval --follow-mode` switches the motion at
the next reset (the scene reads `follow_mode` at every reset).

### The drone_pushed reference (`push_reference`)

The first sweep run ended 30/30 with `drone_pushed_closing`, the model drone input too (closing 7-18 mm from the grasp
point). Isaac's drone stays within 16 mm (mean) / 42 mm (p99) of its hover reference without contact (docstring of
`terminations.drone_pushed`), so 8 cm from it with contact means a push. A PX4 drone lags behind a moving setpoint and
sits off it in wind. Measured without contact (`scripts/px4_track_fit.py record`, 40 s each, drone minus PX4 setpoint):

| motion | mean | p99 | max |
|---|---|---|---|
| hold, calm | 18 mm | 33 mm | 34 mm |
| sweep_y, calm | 62 mm | 105 mm | 108 mm |
| sweep_x, calm | 48 mm | 80 mm | 85 mm |
| hold, side wind 5 m/s (K1) | 71 mm | 102 mm | 103 mm |
| hold, waves 0.3 + tail wind 3 m/s (K2) | 75 mm | 102 mm | 104 mm |

So with the setpoint as the reference any touch counted as a push. `rl_policy_node` now uses where the drone would be
without the touch (`ocean_sim2sim_rl/push_reference.py`, parameter `push_reference`, default `model`): a linear PX4
response model per axis (10 Hz, second order, DC gain 1, fitted on the free-flight sweeps) driven by the setpoint, plus
the drone's offset from it at its last step without contact. Error of the reference within 1 s after a touch without a
push (second half of each record, the node's view of the setpoints), p99:

| record | `model` | `contact` (setpoint + offset at the touch) | `target` (setpoint, as before) |
|---|---|---|---|
| sweep_y | 35 mm | 111 mm | 106 mm |
| sweep_x | 25 mm | 119 mm | 80 mm |
| hold, calm | 17 mm | 18 mm | 31 mm |
| hold, K1 | 17 mm | 20 mm | 94 mm |
| hold, K2 | 13 mm | 25 mm | 107 mm |

`model` is within Isaac's 42 mm everywhere. Each result keeps the largest offset of all three while the term counts
(`push_offset_max`), so the old criterion can still be read (`target` > 0.08 m). Sections 7-11 ran with `target`
(static or hover sine: the PX4 error there is like Isaac's, 18 mm mean).

### Results, calm water

| motion | L1 + model | L1 + ArUco | L2_deploy + ArUco |
|---|---|---|---|
| hold | 10/10 | 9/10 (1 slip) | 10/10 |
| sweep_y, old reference (`target`) | 0/10 | 0/10 | 0/10 |
| sweep_y, `model` | **8/10** | 3/10 | 6/10 |
| sweep_x, old reference | 9/10 | 4/10 | 5/10 |
| sweep_x, `model` | 8/10 | 5/10 | 7/10 |

(hold ran with `target`; there the PX4 error is small.) With `model`, every sweep_y episode would still have failed with
the old reference (`target` offsets 0.13-0.20 m). The pushes left are real: the drone moves on while the fingers close
(2 model input failures at 8.2 and 8.9 cm). The sweep starts about when the policy starts, so the drone is accelerating
from the hover point; at the start the grasp point can already be a few cm outside the training box (y 0.23).

### Results, wind (steady, no gusts; follow hold)

K1 = calm water + side wind 5 m/s (to +y), K2 = waves gain 0.3 + tail wind 3 m/s (to +x), as in `docs/tag_follow.md`.

| condition | L1 + model | L1 + ArUco | L2_deploy + model | L2_deploy + ArUco |
|---|---|---|---|---|
| K1 | 1/10 (9 `drone_pushed_closing`) | 0/10 | **10/10** | 6/10 |
| K2 | 0/3 (3 `drone_collision`) | 0/3 | 8/9 | 9/10 |

**L1 does not work on a drifting boat.** The wind pushes the boat sideways at 0.11 m/s (K1). The L1 base position input
(rest frame) reaches 0.4-0.5 m by the end of an episode, far outside Isaac's base motion (the Stewart platform moves a
few cm around a fixed point), and the policy holds the hand in the world while the follow drone moves with the boat: the
arm pushed the drone sideways by 4-8 cm (relative to the boat) in each L1 failure. The L2 inputs have no horizontal
position, so the policy works in the boat frame and the follow drone is still in it: `L2_deploy` + model 18/19. With a
world-fixed drone (static hover) the boat would leave the reach in seconds (`docs/tag_follow.md` 5), so on a drifting
boat the drone has to follow the boat and the base input has to be L2.

Old reference (`target`) in the same runs: it would have counted a push in 6 of 10 (K2, model) and 8 of 10 (K2, ArUco)
episodes, 2 of 10 in K1 (model), against 1 / 1 / 0 with `model`.

**Was an open problem (K2, waves), fixed 2026-12-29:** twice the drone state broke during a reset (positions of
1e2-1e112 m, NaN); the next reset then hung (sim time stopped) or the episode started with NaN. These episodes are left
out above (K2 L2_deploy + model: 9 valid). Cause (reset repeats with a contact recorder): during the 10 - 20 s PX4 air
start the drone is held on a world-fixed anchor at the hover point while the boat drifts (wind) and heaves (waves)
under it, so the upper arm and the fingers hit the held drone (5 of 6 resets); the stiff contact broke the state or
flipped the drone (PX4 roll failure, disarm, the dropped drone wedged in the arm). Now the air start happens at a
staging point above the hover point and the approach descends from there; a start check fails the reset if the drone
is not armed / far away, and a stalled sim time fails it instead of waiting forever ([`drone_px4.md`](drone_px4.md) 3).
Also the wind offset of the PX4 drone (5 - 9 cm off its setpoint) made every reset wait the 30 s `approach_timeout`; the
approach now also ends when the drone has settled within 8 cm. Checked: 18 K2 resets, 6 K1, 8 calm, all fine.
`rl_eval` gives up after `--reset-tries` (5) failed resets in a row.

## 13. Realistic-view teacher `v2_rvi_teacher` (2026-12-29)

Isaac (server eval, realistic-view grid): 51.0 % (t9 14.6 %); ideal view 33.2 %. The run differs from t9 only in
`drone_estimate` `realistic: all` (finger occlusion from a gripper depth mask, detection rates from the 1280 x 800
sticker test). Neither is ported: with `drone_source:=model` the node uses the plain view (`realistic_dropped`), so the
model input shows this policy the ideal view, where it is weaker in Isaac too. The ArUco input has the real occlusion.

Offline parity (section 4): with `realistic: all` the episodes differ from the first step (Isaac: drone not seen at the
start; ours: seen). With `realistic` removed from a copy of env.yaml: ALL PASS (actions within 1e-3).

Calm water, PX4 static hover, group A placements 0-9, same placements and seeds as sections 7, 8, 11:

| input | `v2_rvi_teacher` | t9 `model_3398` (section 11) |
|---|---|---|
| `L2_deploy` + ArUco | **9/10** (1 `protective_stop`) | 6/10 (3 `drone_pushed_closing`, 1 `failed:slip`) |
| `L2_deploy` + model | 5/10 (3 `drone_pushed_closing`, 1 `protective_stop`, 1 `drone_lost`) | 10/10 |

- t9's numbers used the old `target` reference. With it, rvi + ArUco would be 8/10 (placement 8: 0.109 m).
- Both protective stops look the same: a fast approach (within 1 cm of the grasp point after 0.6-1.0 s), the arm runs
  2-3 cm past it while the fingers close and hits the drone body (207 N; the joint-speed spike stops the arm). In
  Isaac, collisions of this policy also double in the ideal view (11.9 -> 24.5 % of the episodes).
- The pull after the grip (section 10) is there too: the gripped drone moves 13-35 cm in the 1 s confirmation, the TCP
  from x 0.46-0.52 to 0.32-0.38 m and up 5-14 cm (base frame).

### Wave strength and points outside the box (GUI run, 2026-12-29)

`L2_deploy` + ArUco, PX4 static hover, `rl_eval --n 8 --groups A,B,C,D` (the scene takes the groups in the order
B, C, D, A), the same 8 points at each wave gain (one sim launch per gain):

| point (group) | gain 0 | 0.15 | 0.3 | 0.5 |
|---|---|---|---|---|
| `x70_y+00_z95` (B) | success | success | success | success |
| `x55_y+00_z105` (C, above the filter box) | missed | missed | success | success |
| `x55_y-30_z75` (D, not seen at the start) | success | `propeller_strike` | success | `drone_pushed_closing` |
| A (0.51, -0.15, 0.77) | `drone_pushed_closing` | success | success | `drone_pushed_closing` |
| `x55_y-20_z85` (B) | success | `failed:slip` | success | success |
| `x55_y+00_z108` (C) | missed | missed | missed | missed |
| `x80_y+00_z75` (D, in front of the gripper) | `time_out` | `time_out` | `time_out` | `time_out` |
| A (0.46, 0.19, 0.75), box corner | `protective_stop` | `protective_stop` | success | success |
| **total** | 3/8 | 2/8 | 6/8 | 4/8 |

- Second run, same points (gain 0 / 0.15 / 0.3 / 0.5): 2 / 4 / 3 / 2 of 8. Both runs together, without the two points no run reached (`x55_y+00_z108`, `x80_y+00_z75`): 5 / 6 / 9 / 6 of 12. Per point over the 8 runs: `x70_y+00_z95` 7, `x55_y-20_z85` 5, `x55_y-30_z75` 4, A (0.51, -0.15) 4, `x55_y+00_z105` 3 (only with waves 0.3 / 0.5), A corner 3 (gain 0.3 twice, 0.5 once; 0 of 4 at gains 0 and 0.15).
- No trend with the wave gain up to 0.3 (Isaac big): the same point changes its outcome from run to run (the A corner
  point succeeded in the first calm run). 8 episodes per gain only show the behaviour, not a rate.
- The policy searches when the marker is not seen: at `x55_y-30_z75` the arm swings for 1.5-1.7 s (4.3 s at gain 0.5)
  until the first detection, then approaches (t9 drifted down without a measurement, section 10). Not at
  `x80_y+00_z75` (in front, behind the gripper in the view).
- `x55_y+00_z105` is grasped with waves 0.3 / 0.5: the boat heave brings the grasp point under the filter box top.
- The A corner stops: the TCP reaches 1.5 cm at 0.87 s, runs 2-3 cm past the grasp point while the fingers close and
  hits the drone (450 N).

## 14. Image student `v2_rvii_augmd` (wrist RGB-D, 2026-12-29)

drone_grasp_rl's student (Isaac 62.8 % on its realistic-view grid, the best policy so far; `server_copies/
v2_rvii_augmd/parity/README.md` there) reads the wrist camera image besides the teacher's measurements. The node runs
it with the same teacher terms (section 1) plus:

| group | shape | built by (`student_inputs.py`, ported from drone_grasp_rl) |
|---|---|---|
| `student` | 93 | the teacher's 56 inputs with the predictor slot (predicted base pose at 6 future times + drone held flag, 37) after `base` |
| `student_history` | 15 x 37 | last 0.5 s of drone 13, base 14, TCP 3, TCP target 3, actions 4; the first step fills all rows (Isaac Lab `CircularBuffer`) |
| `student_future` | 48 | predictor slot e(tau), tau = 0, 0.1, ..., 1.5 s (`future.py` `predicted_future`: online AR(20) of the measured base channels, drone point held in the rest frame) |
| `student_image` | 4 x 96 x 128 | wrist RGB / 255 and depth / 1.5 m (0 outside 0.29 - 1.5 m), `student_obs.wrist_rgbd` |
| `student_memory` | 9 x 7 | grasp candidates on the drone waist: error, fixed and current quality (quality network `grasp_quality_v2.pt`), place (`memory.py`, `quality.py`) |

The network is drone_grasp_rl's own `StudentModel` (`rl/models.py`, `rl/student_models.py`, copied unchanged with
`mdp/predictor.py` and the quality network into `ocean_sim2sim_rl/isaac_rl/` by `scripts/import_isaac_rl.py`), built
from the run's `agent.yaml` as RSL-RL builds it; it needs `rsl-rl-lib` 5.5.1 and `tensordict` 0.15.6 in the venv
(README). Deterministic (the mean), GRU state reset at each episode start, about 1.3 ms per step on the CPU.

### Running it

```bash
# terminal 1 (venv active): the scene with the student camera (128 x 96 RGB-D on the wrist, section "Camera" below)
ros2 launch ocean_sim2sim_bringup wamv_arm.launch.py ground_truth:=true arm_command:=stream drone_motion:=static \
    student_camera:=true
# terminal 2: the node takes the student checkpoint like a teacher's
ros2 run ocean_sim2sim_rl rl_policy_node --ros-args -p checkpoint:=<runs>/v2_rvii_augmd/model_1499.pt \
    -p base_level:=L2_deploy -p drone_source:=aruco
```

Keys, `rl_eval` and the inputs (`base_level`, `drone_source`) are the same as for the teachers. `-p image_aug:=train`
puts Isaac's training augmentation on the student image (below). Without student
camera frames the start is refused with the reason. With the GUI a third panel **Student input** shows what the
network gets (`/rl/student_view`: RGB | depth, near = bright, black = no valid depth, 4x enlarged).

Per policy step the node takes the student frame of its tick: the newest with a stamp up to the tick, waiting up to
`image_wait` (0.5 s wall) for one no older than `image_tolerance` (9 ms); a step that has to take an older one counts
as `late` in the episode result (`image`: frames, late, age mean / max).

The predictor's 8 s history at an episode start: Isaac fills it with the commanded base motion of the past 8 s plus
the episode's measurement noise (warm start, simulation only). Here it is the real Gazebo past
(`student_inputs.predictor_history`): the true base poses in the new rest frame plus the same noise for L1 / L2, the
IMU estimates for `L2_imu` / `L2_deploy`, as a predictor that runs all the time on the robot would have it.

### Checks

- Network (`scripts/check_student_parity.py`, drone_grasp_rl's parity dump: 4 episodes, the five recorded input
  groups): actions within 0.22 of 5e-4 x the channel's size (Isaac GPU with TF32 against float32 on the CPU: about
  1e-4 relative on every channel, 2.5e-3 on the gripper channel of size 25), GRU state within 8.5e-6, the gripper
  close decision never changes.
- Inputs (`scripts/check_student_inputs.py`): from the dump's teacher columns and predictor output, `student`,
  `student_history`, `student_future` are rebuilt exactly, `student_memory` within 4.3e-7, `student_image` within
  6e-8 from the raw renders. The predictor slot against drone_grasp_rl's own `predicted_future` (run with stand-ins for
  the Isaac Lab managers) on synthetic base motion with marker losses: identical in five settings (stabilize on / off,
  hold / cv, L1 / L2, l2_imu on / off). Its warm-start history is not in the dump, so the dump cannot check it.

### Camera (`student_camera:=true`)

An `rgbd_camera` on the wrist color optical frame, rendered directly at 128 x 96 as Isaac's `TiledCamera` (same
lens: fx = fy = 77.28; clip 0.01 - 20 m; depth = distance to the image plane, +inf on no hit), checked against the
ground truth (calm, drone hovering in view):

- Depth: drone pixels back-projected with the image-plane reading all lie inside the drone's z bounds (the euclidean
  reading: 80 %); at the projected marker centre 0.2601 m against the true 0.2608 m.
- Principal point: Gazebo reads `<cx>` / `<cy>` with the image corner at 0, OpenCV and Isaac with the first pixel
  centre at 0. The 640 x 480 color camera renders the true marker corners 0.50 / 0.51 px left / up of their OpenCV
  projection with its own camera_info. The student camera therefore gets cx 65.14, cy 48.65 (Isaac 64.64 / 48.15 +
  0.5); its render then lines up with the 640 render averaged over 5 x 5 blocks within 0.04 / 0.16 px (with 64.64 /
  48.15: -0.47 / -0.40). The color camera keeps the factory values (0.5 px = 1.3 mrad, 0.6 mm at 0.5 m).
- Timing: Isaac renders at every 30 Hz policy step. A 30 Hz Gazebo camera drifts against the steps (frames 0 - 33 ms
  old), so it runs at 120 Hz (`student_camera_rate`): Gazebo updates a sensor at the first physics step past its
  period, the stamps are 4.2 - 8.3 ms apart, and the frame of a policy step is 4.2 - 8.3 ms old (mean about 6 ms;
  late 0 in all episodes below). Real-time factor 1.0 at 120 Hz as at 30 Hz (calm, headless).
- The scene itself is not Isaac's (lighting, sky, water, materials): the visual gap is what this camera cannot close.

### Results

PX4 static hover, no wind, `rl_eval --n 8 --groups A,B,C,D` (placement i from group i mod 4: the same 8 drone positions
as the wave table of section 13 for B, C, D; two other A draws), both conditions at the same positions, one sim
launch per wave gain (headless):

| point (group) | calm, `L2_deploy` + ArUco | calm, `L1` + model | gain 0.3, `L2_deploy` + ArUco | gain 0.3, `L1` + model | rvi_teacher (section 13, `L2_deploy` + ArUco, 8 runs) |
|---|---|---|---|---|---|
| A (0.53, 0.18, 0.80) | success | success | success | success | (other A draws: 4 / 8, 3 / 8) |
| `x70_y+00_z95` (B) | success | success | success | success | 7 / 8 |
| `x55_y+00_z105` (C, above the filter box) | `failed:missed` | `failed:missed` | success | success | 3 / 8 (only with waves 0.3 / 0.5) |
| `x55_y-30_z75` (D, marker not seen at the start) | success | success | success | success | 4 / 8 |
| A (0.59, -0.01, 0.78) | success | success | success | success | |
| `x55_y-20_z85` (B) | success | success | success | success | 5 / 8 |
| `x55_y+00_z108` (C, above the filter box) | `failed:missed` | `time_out` | `failed:missed` | `failed:missed` | 0 / 8 |
| `x80_y+00_z75` (D, in front of the gripper, not seen) | success | success | success | success | 0 / 8 (`time_out`) |
| **total** | 6/8 | 6/8 | 7/8 | 7/8 | |

- Inside or near the training box (A, B, D) all 24 episodes succeed, with either drone input; only the two C points
  above the filter box fail, as with the teacher: the close command comes with the grasp point still 4 - 10 cm above
  the TCP. `x55_y+00_z105` again only with waves,
  where the heave brings the point under the box top.
- `x80_y+00_z75` (drone in front of the gripper, the marker not in the view at the start): the teacher never found it
  (no search there, section 13); the student approaches it directly with both drone inputs, close command after
  1.2 - 1.9 s at 1.3 - 1.7 cm from the grasp point.
- A first run with the old `rl_eval` (the two conditions of a placement got different points, so only per point):
  B 8/8, A 8/8, C 3/8 (gain 0.3: 1 success, 1 `failed:slip`, 1 `drone_pushed_closing`), D `x55_y-30_z75` and
  `x80_y+00_z75` 4/4, `x95_y+00_z75` (outside the box) 0/2 (`drone_pushed_closing`), `x110_y+00_z75` (out of reach)
  0/2 (`time_out`).
- The pull after the grip is there too: the gripped drone moves 9 - 55 cm in the confirmation (teacher 25 - 36 cm in
  the same scene).
- Timing (32 episodes): the frame of a policy step 6.1 ms old on average, at most 8.33 ms, never late (4038 frames);
  input building + network 9 ms per step on average (p99 at most 23 ms, wall); missed ticks 0.

Isaac 62.8 % is on its realistic-view grid with sea states and drone motion; these 8 points in calm water and gain 0.3
show the behaviour, not a rate.

### Image augmentation (`image_aug:=train`)

Isaac renders depth exactly and evaluates the student on the clean render (the task's default `mode: off`; the parity
dump too), as this camera does. Noise and holes were only in training: `image_aug.wrist_rgbd_aug` `mode: train`
augments 80 % of the training episodes. The node can put the same augmentation on the student image to test the
policy with a noisy image (`-p image_aug:=train`, off by default; `image_aug_p` = share of the episodes, default 1):

- per episode: brightness +-0.2, contrast 0.7-1.3, saturation 0.6-1.4, gamma 0.8-1.25, channel gain 0.85-1.15, pixel
  noise sigma 0-0.03, 3 x 3 blur (20 % of the episodes), depth noise sigma = (0-0.01) x z^2, hole probability 0-0.5,
  occluder probability 0-0.05;
- per step: the pixel and depth noise, up to 3 small holes (no depth return, up to 11 x 15 px), an occluding
  rectangle (random color, no depth return);
- not ported: the background replacement (procedural RGB backgrounds, depth background rendered / none / plane
  around the drone and the fingers): it randomizes Isaac's scene, and the Gazebo scene is another background anyway.

The draws come from the episode seed (`rl_eval`: the same for every condition of a placement) and are in the episode
result (`image.aug`). The GUI panel "Student input" shows the augmented image. `check_student_inputs.py`: against
drone_grasp_rl's `_augment` with the same draws and random numbers (background kept) on 300 dump renders, max
difference 0 (the noise follows the image's memory layout, as `randn_like` there); the per-episode draws against the
Isaac term's own reset (4000 episodes): minimum, maximum and mean of every parameter within 1.1 % of its range. For
comparison, a D456's stereo depth noise is about z^2 x 0.002 m (subpixel 0.08 at 848 x 480, 95 mm baseline: 0.5 mm at
0.5 m, 2 mm at 1 m); the augmentation draws up to 5 times that.

Same scene, placements and seeds as the table above, every episode augmented:

| point (group) | calm, `L2_deploy` + ArUco | calm, `L1` + model | gain 0.3, `L2_deploy` + ArUco | gain 0.3, `L1` + model |
|---|---|---|---|---|
| A (0.53, 0.18, 0.80) | success | success | success | success |
| `x70_y+00_z95` (B) | success | success | `drone_pushed_closing` | success |
| `x55_y+00_z105` (C, above the filter box) | `failed:missed` | `failed:missed` | `failed:missed` | success |
| `x55_y-30_z75` (D) | success | success | success | success |
| A (0.59, -0.01, 0.78) | success | success | success | success |
| `x55_y-20_z85` (B) | success | success | success | success |
| `x55_y+00_z108` (C, above the filter box) | `failed:missed` | `time_out` | `drone_pushed_closing` | `failed:missed` |
| `x80_y+00_z75` (D) | success | success | success | success |
| **total** (clean image) | 6/8 (6/8) | 6/8 (6/8) | 5/8 (7/8) | 7/8 (7/8) |

- Calm water: the same outcome at every point as with the clean image.
- Gain 0.3, ArUco: two points changed, both borderline: `x70_y+00_z95` closed 1.2 cm from the grasp point and pushed
  the drone 8.4 cm (limit 8 cm; with the model input, same noise: success), and `x55_y+00_z105` above the filter box,
  which the clean runs reached only with the heave's help. With 8 episodes per column this is within the run-to-run
  spread seen with the teacher (above).
- Frames 6.0 ms old on average, none late; input building + network 11 ms per step on average (9 ms without).

Teachers on this branch: the teacher path is unchanged (`check_rl_offline.py` with t9: ALL PASS). In Gazebo,
`v2_rvi_teacher`, `L2_deploy` + ArUco, calm, group A placements 0-9, one launch each: main 6/10, this branch 6/10, this
branch with `student_camera:=true` 8/10 (section 13: 9/10). The same placement changes its outcome from run to run
(`drone_pushed_closing` at 0.081 - 0.19 m against the 0.08 m limit, `propeller_strike`, `protective_stop`), so 10
episodes do not separate the three.

### `v2_rvi_augmd` (the realistic view for the teacher too)

drone_grasp_rl trained the same student method twice (2026-12-28): (ii) `v2_rvii_augmd` from teacher t9 with the
realistic marker view only for the student (above), (i) `v2_rvi_augmd` from `v2_rvi_teacher` (section 13), which saw
the realistic view itself. Isaac on its realistic-view grid: (ii) 62.8 %, (i) 47.1 % (its teacher 51.0 %). Same network
and inputs, so it runs unchanged. Same scene, placements and seeds as the tables above, clean image (2026-12-30):

| point (group) | calm, `L2_deploy` + ArUco | calm, `L1` + model | gain 0.3, `L2_deploy` + ArUco | gain 0.3, `L1` + model |
|---|---|---|---|---|
| A (0.53, 0.18, 0.80) | success | `protective_stop` | `drone_pushed_closing` | `propeller_strike` |
| `x70_y+00_z95` (B) | success | success | success | success |
| `x55_y+00_z105` (C, above the filter box) | `failed:missed` | `failed:missed` | success | `failed:missed` |
| `x55_y-30_z75` (D) | success | `time_out` | success | `drone_collision` |
| A (0.59, -0.01, 0.78) | success | `drone_pushed_closing` | success | success |
| `x55_y-20_z85` (B) | success | success | success | success |
| `x55_y+00_z108` (C, above the filter box) | `failed:missed` | `failed:missed` | `failed:missed` | `failed:missed` |
| `x80_y+00_z75` (D, in front of the gripper, not seen) | `time_out` | success | `time_out` | `drone_pushed_closing` |
| **total** (`v2_rvii_augmd`) | 5/8 (6/8) | 3/8 (6/8) | 5/8 (7/8) | 3/8 (7/8) |

- 16 / 32 against 26 / 32 for `v2_rvii_augmd`: the same order as in Isaac, so (ii) stays the choice.
- `x80_y+00_z75` with ArUco: `time_out` in both runs, as its teacher (section 13: 0 / 8, no search); the (ii) student
  reached it every time.
- With `L1` + model it fails in more ways inside the box (protective stop, propeller strike, collision, pushing the
  drone at the close).

### Students without the realistic view (`v2_s2rm9_augmd`, `v2_s2rm9_md`)

The same Ours-C student before the realistic view (task `-StudentF-NoFutTeacher`, teacher t9; env.yaml diff to
`v2_rvii_augmd`: no `realistic`, no `sticker_hide`, student-only marker loss beyond 0.15 m instead of 0.1 m):
`v2_s2rm9_augmd` (augmentation + student-only marker loss; Isaac 64.7 % on the plain grid) and `v2_s2rm9_md` (marker
loss only, no augmentation; Isaac 64.7 % too, but 53.3 % on unseen backgrounds with the far marker removed).
Same scene, placements and seeds as above, clean image, calm + gain 0.3 (16 episodes per cell, 2026-12-30):

| student | `L2_deploy` + ArUco | `L1` + model |
|---|---|---|
| `v2_rvii_augmd` (realistic view for the student) | 13 / 16 | 13 / 16 |
| `v2_s2rm9_augmd` (no realistic view) | 8 / 16 | 12 / 16 |
| `v2_s2rm9_md` (no realistic view, no augmentation) | 8 / 16 | 11 / 16 |
| `v2_rvi_augmd` (realistic view for the teacher too, above) | 10 / 16 | 6 / 16 |

- The model drone input runs with the plain view in Gazebo (`measure.DroneEstimateModel`: `realistic` off), so it
  cannot show the realistic view's effect; there the three t9 students are close (13, 12, 11).
- With ArUco (the marker detected in the image, lost when the fingers cover it near the close) the students trained
  without the realistic view fail at the points inside the box: 7 / 12 each at the A, B, D points against 12 / 12 for
  `v2_rvii_augmd`, 9 of the 10 failures there `drone_pushed_closing` (the close comes late and the gripper pushes the
  drone). `v2_rvii_augmd` never pushed the drone with ArUco and the clean image (once with `image_aug:=train`, above).
  This is the Gazebo counterpart of the reason for the realistic view.
- Augmentation (augmd against md): no difference here (8 / 8, 12 / 11). Isaac showed its effect only with the far
  marker removed on unseen backgrounds; in these runs the marker input is there, so the image is not stressed.

### Other student structures (candidates 9 and 7-R)

The loader takes drone_grasp_rl's three student classes (`student_policy.MODELS`, all in the copied
`student_models.py`), each built from the run's `agent.yaml`:

| class | candidate (agent entry point) | groups read |
|---|---|---|
| `StudentModel` | Ours-C = 2-R+M (`rsl_rl_gru_m_cfg_entry_point`): `v2_rvii_augmd`, `v2_rvi_augmd` | all five (table above) |
| `FrameAttentionModel` | 9 (`rsl_rl_frames_cfg_entry_point`): self-attention over the last 8 steps' tokens | `student` (56), `student_history`, `student_image` |
| `CnnGruModel` | 7-R (`rsl_rl_cnn_gru_cfg_entry_point`): GRU over the query input and the pooled image vector | the same three |

On the `-Student` tasks (candidates 9, 7-R) `student` is the teacher's 56 inputs alone (no predictor slot). The env
there still computes the predictor and the candidate tokens, but these networks do not read them, so the node builds
only the groups the run reads (`StudentInputs`: the predictor runs only when its output is read). The recurrent state
(9: the past frame tokens and their valid mask; 7-R: the GRU) is reset at each episode start, as Isaac's
`policy.reset(dones)`.

Checks so far, with the smoke checkpoints of the realistic-view runs (`smoke_rvii9`, `smoke_rvii7r`, 1 iteration):
both load strictly, step, and reset (no valid frame / GRU 0 after a reset). From the `v2_rvii_augmd` dump's teacher
columns, the 56-input `student` equals the dump's 93-input `student` without the predictor slot, and
`student_history` the dump's (difference 0; same terms, `realistic: all`, no student-only marker loss). In Gazebo
(calm, `L2_deploy` + ArUco, 2 episodes each) both run end to end (frames, groups, recurrent state; the 1-iteration
networks do not grasp), and `v2_rvii_augmd` after the change: 2 / 2, the five checks above unchanged. Network parity
needs a dump of each trained run: `check_student_parity.py` replays the groups the run reads and compares the actions,
and the recurrent state where the dump has it (`gru_h_out`, `frame_buf_out`).

#### Candidate 9 `v2_rvii9_augmd` (2026-12-30)

The (ii) recipe of `v2_rvii_augmd` (teacher t9, the realistic view for the student only, augmentation + marker loss) on
candidate 9 (`FrameAttentionModel`, task `-Stab-Yaw-Student-NoFutTeacher-Aruco`, 1500 iterations). Checks with its
parity dump (4 episodes, TF32 off there): actions within 4.8e-6 (0.00 of the tolerance), the frame buffer state
within 9.5e-7, the gripper close decision never changes; `check_student_inputs.py`: `student`, `student_history`
exact, `student_image` within 6e-8, predictor and image augmentation unchanged (PASS).

Same scene, placements and seeds as the tables above, clean image:

| point (group) | calm, `L2_deploy` + ArUco | calm, `L1` + model | gain 0.3, `L2_deploy` + ArUco | gain 0.3, `L1` + model |
|---|---|---|---|---|
| A (0.53, 0.18, 0.80) | success | `failed:opened` | success | success |
| `x70_y+00_z95` (B) | `drone_pushed_closing` | success | success | success |
| `x55_y+00_z105` (C, above the filter box) | `failed:missed` | `failed:missed` | `failed:missed` | success |
| `x55_y-30_z75` (D) | success | success | success | `drone_lost` |
| A (0.59, -0.01, 0.78) | success | success | success | success |
| `x55_y-20_z85` (B) | success | success | success | success |
| `x55_y+00_z108` (C, above the filter box) | `failed:missed` | `time_out` | success | `failed:missed` |
| `x80_y+00_z75` (D, in front of the gripper, not seen) | `time_out` | success | `time_out` | success |
| **total** (`v2_rvii_augmd`) | 4/8 (6/8) | 5/8 (6/8) | 6/8 (7/8) | 6/8 (7/8) |

- 21 / 32 against 26 / 32 for `v2_rvii_augmd` (ArUco 10 / 16, model 11 / 16; at the A, B, D points 9 / 12 and
  10 / 12 against 12 / 12 each).
- `x80_y+00_z75` with ArUco: `time_out` in both runs, the marker never detected (0 of about 300 images), the gripper
  stays 18 - 24 cm away; with the model input it succeeds. As `v2_rvi_augmd` and the teacher: no search for a drone
  the marker input does not show. `v2_rvii_augmd`, which also reads the predictor slot and the candidate memory,
  reached it every time.
- `drone_lost` (gain 0.3, model): at 0.83 s, 37 cm from the grasp point, the drone is kicked off (velocity jump,
  spin) at the moment the arm's `link2` reports a 140 N contact (protective stop limit 150 N): most likely the arm
  hit the drone during a fast sideways move. `drone_collision` did not fire because the contact fell between two
  policy steps; the node reads the contact force at the step as Isaac does (`net_forces_w`, `history_length=1`).
- `x55_y+00_z108` (above the filter box) with ArUco and gain 0.3: the first success at this point (the students above
  0 / 16, `v2_rvi_teacher` 0 / 8 in section 13); one episode, with the heave's help as at `x55_y+00_z105`.
- Timing: frames 6.1 ms old on average, at most 8.33 ms, never late (4135 frames); input building + network 8.3 ms per
  step on average.

#### Candidate 7-R `v2_rvii7r_augmd` (2026-12-31)

The same recipe on candidate 7-R (`CnnGruModel`, same task, 1500 iterations). Parity dump: actions within 6.4e-5
(0.01 of the tolerance), GRU state within 8.2e-6, the gripper close decision never changes; `check_student_inputs.py`
PASS as for candidate 9. Same scene, placements and seeds, clean image:

| point (group) | calm, `L2_deploy` + ArUco | calm, `L1` + model | gain 0.3, `L2_deploy` + ArUco | gain 0.3, `L1` + model |
|---|---|---|---|---|
| A (0.53, 0.18, 0.80) | success | success | success | success |
| `x70_y+00_z95` (B) | success | success | success | success |
| `x55_y+00_z105` (C, above the filter box) | `failed:missed` | `failed:missed` | success | `failed:missed` |
| `x55_y-30_z75` (D) | success | success | success | success |
| A (0.59, -0.01, 0.78) | success | success | success | success |
| `x55_y-20_z85` (B) | success | success | success | success |
| `x55_y+00_z108` (C, above the filter box) | `time_out` | `time_out` | `failed:missed` | `failed:missed` |
| `x80_y+00_z75` (D, in front of the gripper, not seen) | `time_out` | success | `drone_pushed_closing` | success |
| **total** (`v2_rvii_augmd`) | 5/8 (6/8) | 6/8 (6/8) | 6/8 (7/8) | 6/8 (7/8) |

- 23 / 32 (ArUco 11 / 16, model 12 / 16). At the A, B, D points: ArUco 10 / 12, model 12 / 12; the two ArUco failures
  are both at `x80_y+00_z75`.
- `x80_y+00_z75` with ArUco: in calm water the marker is never detected (0 of 301 images) and the gripper stays 18 cm
  away, as candidate 9; with waves the boat motion brings the marker into view (17 detections), the arm goes in late
  and closes 6.7 cm from the grasp point, pushing the drone 31 cm. With the model input it succeeds in both runs, but
  slowly (8.1 s; `v2_rvii_augmd` 4.1 - 4.5 s).
- The realistic-view students (ii) in Gazebo against Isaac's realistic-view grid (new evaluation judge, drone_grasp_rl
  `v2_plan.md` 12/31): Ours-C `v2_rvii_augmd` 26 / 32 (Isaac 70.1 %), 7-R 23 / 32 (66.9 %), 9 21 / 32 (64.3 %): the same
  order. The gap is in the marker-less start in front of the gripper and, for 9, in pushing the drone inside the box.
- Timing: frames 6.1 ms old on average, at most 8.33 ms, never late (4498 frames); input building + network 7.6 ms per
  step on average.

#### The evaluation judge without the stall condition (`judge:=eval`, 2026-12-31)

drone_grasp_rl evaluates since 2026-12-30 with the stall condition off (`stall_speed=1000.0`, training unchanged):
0.5 s inside the angle range (0.5 - 0.7 rad) confirms the grasp, the fingers need not stop. `-p judge:=eval` does the
same here (parameter table above). An empty close must not confirm: Isaac's passes the range in 0.4 s; in Gazebo the 47
missed closes of the runs above stayed 0.37 - 0.40 s in it (30 Hz samples), below the 0.5 s.

The three realistic-view students again, same scene, placements and seeds as the tables above (`train` = the tables
above):

| student | judge | `L2_deploy` + ArUco | `L1` + model | total |
|---|---|---|---|---|
| `v2_rvii_augmd` (Ours-C) | train / eval | 13/16 / 13/16 | 13/16 / 13/16 | 26/32 / 26/32 |
| `v2_rvii7r_augmd` (7-R) | train / eval | 11/16 / 10/16 | 12/16 / 13/16 | 23/32 / 23/32 |
| `v2_rvii9_augmd` (9) | train / eval | 10/16 / 9/16 | 11/16 / 12/16 | 21/32 / 21/32 |

- Totals and order unchanged. Isaac's rates rose with this judge (Ours 64.7 -> 71.2 % on the plain grid: grasps whose
  fingers kept moving were not confirmed before); the Gazebo failures are of other kinds (misses above the filter box,
  no search for the unseen drone at `x80_y+00_z75`).
- The confirmation comes 1.43 - 1.47 s after the close command (train: 1.57 - 2.43 s), 0.44 s earlier on average in
  the 65 episodes that succeed with both; the pull after the grip now falls in the hold, so the drone displacement
  counted in the closing stage drops from 2.1 cm to 0.1 cm on average.
- Calm water (the runs repeat closely): 2 of 48 episodes change, both candidate 9 and both to success
  (`failed:opened`, and `drone_pushed_closing` with a 3.6 cm push, which now ends the closing stage before the pull).
- Gain 0.3: 10 of 48 change, both ways, mostly at the two C points above the filter box, where the outcome depends on
  the wave phase at the close (not repeated between launches). Two candidate 9 episodes fail in the hold instead
  (`failed:slip`, `failed:opened`): confirmed 0.07 - 0.17 s earlier, while the fingers were still moving.

### Limits

- The predictor history at the start is the real past (above), Isaac's is the commanded motion: the first 8 s of an
  Isaac episode see a predictor that already knows the motion, here it knows the measured past.
- The image is 4 - 8 ms old at the policy step (Isaac 0 ms).
- The visual gap: Gazebo's lighting, materials, water and sky are not Isaac's (the drone and marker models are the
  same files). The student succeeds at every reachable point in the box with this view, so the gap does not stop it
  here; it was not measured further (no randomized lighting / textures).
- Real robot: the inputs are the deployable ones (`L2_deploy`, ArUco, the wrist D456 color and depth at 128 x 96).
  Gazebo's depth is exact, as Isaac's; the real D456 depth (holes at edges and on thin parts such as the propellers,
  the color-depth registration) is not modelled. Generic noise and holes: `image_aug:=train` (above). The minimum
  range (no depth closer than 0.29 m) is in the input encoding on both sides.
- Propeller keep-out: the action layer (from Isaac) pushes the arm target out of 10.6 cm around the propeller hubs
  using the true drone pose, also with `L2_deploy` + ArUco; on the robot it would need the ArUco estimate.
