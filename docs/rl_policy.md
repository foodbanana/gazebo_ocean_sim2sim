# RL grasp policy (drone_grasp_rl v2) in Gazebo

`ocean_sim2sim_rl` runs a drone_grasp_rl v2 policy (Isaac Lab task `DroneGraspRl-V2-Grasp-RB10-...`, RSL-RL
checkpoint) on the Gazebo ocean scene: WAM-V + RB10 + RH-P12-RN + wrist D456, SPRY+ ArUco drone. The goal is to
evaluate the Isaac-trained policy under the Gazebo boat, arm and drone, and to tell grasp failures caused by
uncertain base measurement apart from failures of the policy itself.

Status: step 1 (offline port + parity check) done. The ROS node, the Gazebo wiring and the evaluation follow.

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
