# PX4 SITL 드론 (Isaac Sim 과 같은 연결·추력 모델)

작성: 2026-11-03 · 패키지 `ocean_sim2sim_drone`

Isaac Sim (`data_collection_ur5_gripper` `docs/drone_flight.md` 13·14장) 의 PX4 드론을 Gazebo 로 옮겼다.
PX4 v1.16.0 실제 펌웨어가 드론을 날리고, MAVLink 연결·가상 센서·추력 모델·PX4 파라미터는 Isaac Sim 코드를 그대로 옮겼다.

## 1. 구조

```text
 Gazebo (물리 240 Hz)                              px4_bridge_node (Python venv)                 PX4 SITL v1.16.0
 DroneLockstep 플러그인 (C++)  ── TCP 4570 ──▶  2 스텝마다 (120 Hz) 상태 받음         ── TCP 4560 ──▶ EKF2 (모션캡처)
   상태 보내고 응답까지 기다림 ◀── 몸체 힘·토크 ──  가상 센서 (IMU 자세 차분, 기압, 지자기,   lockstep     위치→자세→각속도
   (lockstep), 매 스텝 적용                          모션캡처 100 Hz·20 ms·1 mm/0.3°)          ◀── 모터 u ──
                                                    모터 u → ω = 1000u + 100 → 지연 → kω²
 scene_node: /sim/reset, /sim/drone_kill ──────▶   PX4Commander (offboard 20 Hz)        ── UDP 14540 ─▶
                                                    CLI drone_cmd.py (UDP 14600)
```

| 파일 | 역할 | 출처 |
|---|---|---|
| `src/DroneLockstep.cc` | Gazebo 시스템: 1/120 s 마다 상태 보내고 응답 (힘·토크 6 + 프로펠러 관절 속도 4) 까지 기다림, 매 스텝 적용 (속도 = JointVelocityCmd, `<rotor_joints>`) | 새로 |
| `ocean_sim2sim_drone/flight.py` | 추력 모델 (한 스텝 지연, 모터 지연 12.5/25 ms, kω², 반토크, 공기저항) | Isaac `drone_flight.py` |
| `ocean_sim2sim_drone/sensors.py`, `pegasus_geo_mag.py` | 가상 센서 (같은 seed 면 Isaac 과 값이 같음) | Isaac `px4_sensors.py` (Pegasus, BSD-3) |
| `ocean_sim2sim_drone/px4_link.py` | PX4 실행·재시작, MAVLink HIL lockstep, PX4 파라미터 | Isaac `px4_bridge.py` |
| `ocean_sim2sim_drone/commander.py` | Offboard 목표·arm·kill, 사인파 hover (small/mid/big) | Isaac `drone_cmd.py`, `drone_flight.py` |
| `scripts/px4_bridge_node.py` | ROS 노드: 서비스 `/drone/px4/{restart,arm,kill,status}`, `/drone/px4/reference_cmd`, `/drone/px4/state` | 새로 |
| `config/drone_px4.yaml` | 포트, 모션캡처·EKF2 파라미터, hover 프리셋 (값마다 출처 주석) | Isaac `px4_sitl.yaml`, `drone_iris.yaml` |

드론 물리값 (질량 0.8 kg, 무게중심, 관성, 로터 위치·방향, 추력 상수) 은 Isaac Sim PhysX 에서 꺼낸
`ocean_sim2sim_gazebo/models/iris_075/meshes/collision_isaac/isaac_flight.yaml` 하나를 Gazebo 모델·브리지·PX4 파라미터가 같이 쓴다.
PX4 파라미터: `CA_ROTORi_PX/PY` = 로터 위치, `MC_ROLLRATE_K` 0.2456, `MC_PITCHRATE_K`·`MC_YAWRATE_K` 0.1484 (Isaac 로그와 같음).

드론은 `drone:=` 로 고른다 (`iris` = 위 파일, `spry_plus` / `spry_plus_aruco` = 모델 폴더의 `flight.yaml`, [`spry_plus.md`](spry_plus.md)).
비행 파일의 `px4.params` 가 가장 우선이다 (SPRY+: `MPC_THR_HOVER` 0.608, `MPC_TKO_RAMP_T` 0, `MC_YAWRATE_MAX` 30).
`MC_*RATE_K` 는 drone_grasp_rl 식 (2026-12-28 옮김): (I / I_ref) / (토크 / 토크_ref), 토크 = 팔 × 호버 근처 모터 명령당 추력 변화
`2 k ω_hover s` (yaw 는 반토크 `2 c ω_hover s`). 비행 파일에 `reference_hover_thrust_slope` / `reference_hover_moment_slope` 가 없으면
(Iris) 1 로 두어 예전 식과 같다. 검사: `ros2 run ocean_sim2sim_drone check_px4.py` ([`spry_plus.md`](spry_plus.md) 4).

## 2. 실행

```bash
cd ~/vrx_ws && source /opt/ros/jazzy/setup.bash && source .venv/bin/activate && source install/setup.bash   # venv: README
ros2 launch ocean_sim2sim_bringup wamv_arm.launch.py                   # drone_mode:=px4 drone_motion:=hover hover_preset:=mid (기본)
ros2 launch ocean_sim2sim_bringup wamv_arm.launch.py drone_mode:=fixed # PX4 없이 world 고정 드론 (예전)
ros2 launch ocean_sim2sim_bringup wamv_arm.launch.py prop_spin:=false   # 프로펠러 멈춤 (Isaac headless 기본). 기본 true = Isaac 규칙으로 돎
python3 src/gazebo_ocean_sim2sim/ocean_sim2sim_drone/scripts/drone_cmd.py status   # goto x y z | hold | land | kill
```

## 3. 공중 시작 (리셋)

바다에는 바닥이 없어 Isaac Sim 처럼 바닥에서 이륙하지 않는다 (2026-11-03 사용자 결정 C). `/sim/reset`:

1. PX4 armed 면 kill → 드론·앵커 지움 → 팔 시작 자세
2. 드론을 새 위치 **위 대기점**에 앵커로 고정해 띄움 (2026-12-29): 높이 = max(정지점 + `stage_lift` 0.30 m, 로봇 base 기준
   `stage_min_z` 1.25 m). 시작 자세 팔의 가장 높은 곳은 0.87 m (팔꿈치), 드론은 몸체 원점 아래 0.05 m 까지.
   앵커는 world 에 고정이라 공중 시작 10 ~ 20 s 동안 보트가 바람에 떠밀리고 파도에 오르내린다. 정지점에서 띄우면
   윗팔 (link2 / link3) 과 손가락이 묶인 드론을 쳤다 (K2 파도 0.3 + 바람 3 m/s 리셋 6 번 중 5 번): 고정된 물체와
   위치 제어 팔의 딱딱한 접촉이라 드론 상태가 터지거나 (위치 1e2 ~ 1e112 m) 뒤집혀 PX4 가 roll 오류로 시동을 끄고,
   떨어진 드론이 팔에 끼어 시뮬레이션이 멈췄다. `stage_lift:=0` = 예전처럼 정지점에서
3. `/drone/px4/restart`: PX4 새로 시작 (lockstep 연결 약 2 s) + EKF 대기 5 s (Isaac 과 같음)
4. `/drone/px4/arm`: PX4 원점을 실제 위치에 맞추고 Offboard·arm (약 2 s)
5. 목표를 10 cm 위로 → PX4 이륙 램프로 추력이 오름 → **총추력 = 무게 (7.85 N) 인 순간 앵커를 놓고** 목표를 원래 위치로
6. 안정 5 s (Isaac 과 같음)
7. **접근 (2026-12-23, Gazebo 만; 2026-12-29 대기점에서 2 단계)**: 대기점에서 띄웠거나, 바람에 보트가 떠밀려 드론이
   hover 점에서 벗어나 있으면 scene 이 bridge 의 reference mode follow 로 직접 데려간다:
   `/drone/px4/setpoint` 10 Hz, 목표 = 지금 보트의 hover 점 (로봇 base 를 `base_average` 5 s 동안 직선 맞춤해 마지막 시점 값) +
   보트 떠밀림 속도 앞먹임 + 방향. 대기점에서 띄웠으면 먼저 대기 높이 그대로 정지점 바로 위로 (수평 오차 < 0.15 m
   0.5 s, 또는 안정, 또는 시간 제한의 절반), 그다음 `stage_descent_speed` 0.3 m/s 로 수직 하강.
   끝 = `approach_tol` (0.05 m) 안에 0.5 s 머묾, 또는 **안정**: `approach_settle_window` 2 s 동안 hover 점에 대해
   `approach_settle_speed` 2 cm/s 보다 덜 움직이고 평균 오차 < `approach_max_error` 0.08 m (꾸준한 바람에서 드론은
   setpoint 보다 바람 쪽으로 5 ~ 9 cm 밀려 있어 (3 m/s) 0.05 m 를 못 채우고 매번 30 s 를 기다렸다. 놓은 직후에는
   바람에 최대 0.85 m 밀렸다가 20 ~ 30 s 에 걸쳐 돌아오므로, 0.15 m 로 두면 아직 13 cm 어긋난 채 끝났다). 최대
   `approach_timeout` 30 s (평가 대상이 아닌 장면 배치. 실제 위치를 쓰는 것은 처음 배치와 같음). 리셋 답 JSON 의
   `approach` 에 시작·끝 오차, 남은 오프셋, 끝난 이유 (`done`: tol / settled / timeout), 단계별 시간이 남는다.
   이어서 **시작 검사**: PX4 armed, 드론 위치가 유한하고 hover 점에서 `start_max_error` 0.5 m 안. 아니면 리셋 실패
   (다음 리셋이 드론을 지우고 PX4 를 다시 시작; `rl_eval` 은 연속 `--reset-tries` 5 번까지 다시 부름). scene 이
   기다리는 동안 sim 시간이 `stall_timeout` 30 s (실제 시간) 동안 멈춰 있어도 리셋 실패 (예전에는 끝없이 기다림)
8. 드론 움직임 시작 (hover mid, seed = 리셋 seed + 1,000,000, Isaac 과 같음; follow 면 태그 추종, [`tag_follow.md`](tag_follow.md))

**대기점 검증 (2026-12-29, 리셋 연속, 접촉 기록)**: K2 (파도 0.3 + 뒷바람 3 m/s) 18 번, 잔잔한 물 8 번, K1 (옆바람 5 m/s)
6 번 모두 성공. 공중 시작 동안 드론-팔 접촉 0 번 (대기점 없이 K2 6 번 중 5 번), 접근 시간 초과 0 번 (6 번 중 4 번).

| 조건 (마지막 설정) | 리셋 (sim) | 접근 끝 | 남은 오차 |
|---|---|---|---|
| 잔잔한 물 (4 번) | 22.1 ~ 22.4 s | `tol`, 4.1 ~ 4.5 s | 3 ~ 4 mm |
| K2 (6 번) | 33.9 ~ 38.4 s | `settled`, 15.9 ~ 20.4 s | 4.9 ~ 8.0 cm (바람 쪽) |
| K1 (6 번, 하강 끝 감속 전) | 30.1 ~ 31.1 s | `settled`, 12.2 ~ 13.0 s | 6.8 ~ 7.4 cm (바람 쪽) |

- 하강 끝에서 hover 점 아래로 지나침 1.5 ~ 2.2 cm (끝에서 감속하지 않으면 1.3 ~ 5.4 cm). 시작 자세 손가락 끝은 0.606 m,
  가장 낮은 드론 (잡는 점 0.70 m) 의 아랫면은 0.659 m
- 파도 0.3 에서는 정책 없이 기다리는 동안 보트가 올라와 열린 그리퍼가 떠 있는 드론에 닿는 일이 있다 (기다림 18 번 중
  2 번, 짧은 접촉). 리셋이 아니라 장면 자체
- 실행마다 시작 후 12.27 s 에 찍히던 보호 정지 (link2 917.8 N, 첫 리셋에서 풀림) 가 대기점에서는 없다. 처음 드론을
  hover 점에 만들던 시점과 겹쳤다 (정확한 접촉 상대는 확인 못 함)

| 항목 | Gazebo | Isaac Sim |
|---|---|---|
| 리셋 시간 (sim) | 22.6 s | 24 s |
| 놓은 직후 | 높이 −23 mm, 앞으로 +10 cm 쏠렸다 약 4 s 에 돌아옴 | (바닥 이륙) 앞으로 최대 20 cm 쏠렸다 3 s 에 돌아옴 |
| 안정 뒤 위치 오차 | 축마다 7~10 mm | 6~7 mm |
| 호버 RMS (5 s 이후) | 14~24 mm | 19.5 mm |
| RTF | 1.00 | 0.96 |

- 놓는 순간을 일찍 (무게의 90 %, 목표 +3 cm) 하면 높이가 −70 mm 까지 떨어져 더 나빴다
- 앞쪽 쏠림: 앵커에 묶인 동안 PX4 자세 적분이 쌓이는 것으로 보임 (놓기 직전 앞뒤 로터 속도 차이가 기하 균형보다 큼)

## 4. 파지 데모 (잔잔한 물, drone_motion static = Isaac grasp_demo, 2026-11-03)

| 케이스 | Isaac Sim (PX4) | Gazebo (PX4) | 기대대로 |
|---|---|---|---|
| success | held. 밀림 9.2 mm, 접촉력 27 N, 내려앉음 1.0 mm, 회전 0.9° | held. 밀림 10.6 mm, **48 N**, 0.02 mm, 0.2° | 맞음 |
| offset_y | held. 밀림 4.2 mm, 0.3 mm, 0.5° | held. 3.5 mm, 2.1 mm, 0.4° | 맞음 |
| offset_x | held. 밀림 4.4 mm, 1.4 mm, 1.7° | held. 10.3 mm, 2.2 mm, **7.0°** | 맞음 |
| empty | no_grasp_empty (64.1°) | no_grasp_empty (65.0°) | 맞음 |
| miss | no_grasp_empty (드론이 32 mm 밀려 빠짐) | **잡힘** (33°, 밀림 19.9 mm) → held | 틀림 |

- 잡은 채 모터 1 s: 드론 흔들림 0.03 mm (Isaac 0.03 mm), 손가락 힘 흔들림 0.16 N (Isaac 0.05 N)
- 고정 드론일 때와 달리 드론이 밀린다 (밀림 3.5~20 mm). miss 는 Isaac 보다 덜 밀려 (20 vs 32 mm) 몸체 아랫부분이 잡힘 → gap
- 접촉력이 Isaac 보다 크다 (33~48 N vs 27 N)

## 5. 보트 IMU (`/base/imu`)

**위치: 로봇 베이스 바로 뒤 갑판 윗면** `wamv/base_link` 기준 (−0.15, 0, 1.3) (2026-11-04 사용자 결정: 실제로는 배의 IMU 를 받는 것이 아니라
우리가 로봇 베이스 근처에 직접 설치. 판 아래는 설치가 어려워 옆 갑판 위, 팔이 일하는 앞쪽 (+x) 이 아닌 뒤쪽. 축 = 로봇 베이스 축.
로봇 베이스 (0, 0, 1.3) 와 0.15 m: 회전 때문의 가속도 차이는 IMU 잡음보다 작음). 이전: VRX 기본 WAM-V IMU 위치 (0.3, −0.2, 1.3).
확인 (2026-11-04): 정지 비력 (−0.07, 0.05, 9.76) m/s², 파지 데모 5 케이스 중 팔이 IMU 에 닿지 않음 (보호 정지 접촉 0 N). 100 Hz, VRX 잡음 (자이로 0.009 rad/s 등),
`sensor_msgs/Imu` 비력 (정지 = +9.81). Isaac Sim 학습 데이터 (`/base/imu` 120 Hz, 잡음 없음, 로봇 base 강체) 와 주기·잡음·위치가 다르다 → gap.
**주기는 100 Hz 유지 (2026-11-04 사용자 결정)**: 실제 배에서 받은 IMU 데이터가 100 Hz 라 실물 기준으로 둔다. 물리 240 Hz 와 나눠떨어지지 않아
샘플 간격이 고르지 않을 수 있지만, 정책 클라이언트는 직전 40 ms 평균을 쓰므로 영향은 작다. Isaac Sim 쪽 (120 Hz) 을 나중에 100 Hz 로 맞추면
학습·sim2sim·실물이 같은 주기가 된다.
frame_id 는 Gazebo 이름 (`wamv/wamv/imu_wamv_link/imu_wamv_sensor`, Isaac `imu_link`).

`/base/odom` (`nav_msgs/Odometry`, Isaac Sim `ros2_iface.yaml` base 와 같은 형식, scene_node): 30 Hz, stamp = sim time 1/30 s 배수,
frame `odom` = 에피소드 시작 (리셋이 끝난 순간) 의 로봇 base 자세, child `robot_mount` (Isaac Stewart 의 "윗판 가운데 = 로봇 base 자리" 와 같은 뜻),
위치 R0ᵀ(p − p0), 자세 R0ᵀR, twist 는 child 좌표계. 보트 odometry (50 Hz) 가 올 때마다 지난 1/30 s 시각을 빠짐없이 냄 (직전 값 유지).
확인: 30.0 Hz, 간격 33.33 ms 고정, 파도에서 상하 71 mm.

## 6. 해 보고 고친 것

- **rclpy MultiThreadedExecutor 가 서비스 대기 중 빈 루프를 돌아 GIL 을 차지** → lockstep 이 10 배 느려짐 (RTF 0.07). EventsExecutor 로 1.00
- **Gazebo 시간은 정수 ns**: 1/240 s 두 번이 1/120 s 와 같지 않아 가끔 한 번 건너뜀 (12.5 ms) → 플러그인이 스텝 수를 셈
- **arm 직후 바로 놓으면 떨어짐**: PX4 가 착지 상태로 보고 공회전 (ω 101 rad/s) → 이륙 램프로 추력을 올린 뒤 놓음
- 이전 시험의 Gazebo 가 남아 두 서버가 돌면 모든 것이 느려지고 컨트롤러가 안 뜸 → 종료 확인

## 7. 프로펠러 링크·회전 뒤 확인 (2026-11-03)

드론을 Isaac Sim 구조 (몸체 + 로터 링크 4 개 + 회전 관절, 로터 충돌, 링크별 질량) 와 Isaac 메시·색 (빨간 테이프는 정확히) 으로 바꾼 뒤:

- 호버 RTF 1.00 (프로펠러 회전 켬·끔 같음). **잡고 있는 동안 RTF 0.43~0.47** — 이전 한 링크 모델도 0.47 로 같음 (새 모델 탓 아님).
  손가락 메시 ↔ 드론 볼록 조각 32 개 접촉 계산 (Isaac Sim 은 잡은 채 0.69). lockstep 이라 결과는 같고 시간만 더 걸림
- 잔잔한 물 success·offset_y held, offset_x slip (모터 정지 뒤 회전 10.4° > 10°)
- **모터 정지 뒤 드론이 두 손가락 접촉점을 잇는 축 둘레로 기우는 일이 잦다**: 0.12 s 에 10° 까지 가속하며 기울기도 함. 실행마다 1~10° (기준 10° 경계).
  로터 충돌을 빼도, 관절을 고정해도, 이전 한 링크 모델에서도 생김 (고정 드론에서 5.5°·10.7° 기록) → 모델 변경 탓이 아니라
  선 접촉 둘레 비틀림을 마찰이 버티지 못하는 접촉 처리 차이로 봄 (Isaac Sim 0.9~1.7°). gap 으로 기록, 원인은 더 확인 필요
- 판정기: 링크마다 접촉 센서가 같은 토픽 `/drone/contacts` 로 내므로 `grasp_demo.py` 가 같은 시각 메시지를 합침

## 8. 모터 정지 뒤 드론이 기우는 원인 (2026-11-03 조사)

**기록 (잔잔한 물, success, 원래 메시 손가락 + Bullet)**: 모터 정지 순간부터 드론이 손가락 축 (드론 y) 둘레로 돌다가 1~3 s 뒤 −6.8° 에서 멈춤
(넘어지는 것이 아니라 새 균형). 잡고 있는 동안 오른손가락 끝 (r2) 이 드론 볼록 조각에 **최대 4.8 mm 파고들고** (왼쪽 0.06 mm),
멈춘 뒤 r2 접촉점이 파지면 앞 끝 (x ≈ +12 mm, 파지면 ±13 mm) 에 몰림 → 손가락 끝 모서리를 축으로 무게중심 (x ≈ 0) 이 12 mm 어긋나 기움.

**확인 실험 (각 3 회, Gazebo 하나만 떠 있는 것 확인)**

| 조건 | 모터 정지 뒤 기울기 | 결과 | 잡은 동안 RTF |
|---|---|---|---|
| E0 지금 (원래 메시 손가락, Bullet) | 2.3°, 7.0°, 11.6° | held 2, slip 1 | 0.24~0.37 |
| E1 볼록 손가락 (`collision_meshes:=convex`), Bullet | 0.3°, 1.3° | held 2, 그리퍼가 멈추지 않아 grasp_timeout 1 | 0.70~0.76 |
| E2 원래 메시 손가락, **FCL** 충돌 검출 | 0.05°, 3.3°, 2.3° | **held 3** | **1.00** |
| (Isaac Sim) | 0.9~1.7° | | 0.69 |

→ **원인: Bullet 의 "메시 손가락 ↔ 볼록 드론 조각" 접촉 계산** (깊게 파고들고 접촉점이 파지면 가장자리로 몰림). 충돌 검출기나 손가락
충돌 형상을 바꾸면 크게 줄고, 접촉 계산이 가벼워져 RTF 도 오른다. 바꿀지는 다른 시험 (그리퍼 힘·마찰 G1~G4, 손가락끼리 충돌, 보호 정지,
파도 RTF) 을 다시 돌려 보고 정함. Bullet 을 고른 이유는 ODE 가 자기 충돌을 켜면 RTF 0.4 였기 때문 (FCL 은 그때 시험 안 함)

### 충돌 검출기 비교 (2026-11-04, DART 물리 엔진 안에서 검출기만 바꿈, 임시 world 복사본) → **Bullet 유지 (사용자 결정)**

물리 엔진은 계속 DART (`<physics type="dart">`). 바꿀 수 있는 것은 그 안의 충돌 검출기 (`<dart><collision_detector>`): bullet | fcl | ode | dart.

| 항목 | **bullet (지금)** | fcl | dart (DART 자체) | Isaac Sim |
|---|---|---|---|---|
| E 빈손 닫기 | 1.134 rad (손가락끼리 안 닿음) | 1.118 rad (닿음) | 1.134 rad (안 닿음) | 1.121 rad |
| G3 손가락별 수직력 (r2 / l2) | 26.6 / 26.6 N | 43~46 / 86~96 N (비대칭) | 접촉 없음 | 22~25 N |
| G3 미끄럼 힘 | 27~32 N (2026-11-04 다시 잼) | (무효: 남은 브리지로 잘못 잰 값 9.5~9.8 N, 다시 재지 않음) | (잡지 못함) | 19.1 N |
| G1 0.2 kg 미끄러짐 | 0.07 mm | 2.43 mm | | < 1 mm |
| G4 0.5 kg 미끄러짐 / 관절 떨림 | 0.14 mm / 0.0001° | 8.15 mm / 2.06° | | 박스 떨림 < 0.1 mm |
| H 0.8 / 0.96 / 1.2 kg 미끄러짐 | 0.19 / 0.23 / 0.28 mm | 15.4 / 2.8 / 12.5 mm | | |
| 보호 정지 (충돌·관절 점프·리셋 복구) | 동작 | 동작 | 접촉 판정 불가 | |
| PX4 파지 데모 (5 케이스) | 4/5 | 5/5 | | 5/5 |
| miss 케이스 | 20 mm 밀린 뒤 잡힘 | 32 mm 밀려 빠짐 (Isaac 과 같음) | | 32 mm 밀려 빠짐 |
| 모터 정지 뒤 기울기 | 1~10° | 0.01~3.0° | | 0.5~1.7° |
| 드론을 잡은 동안 RTF | 0.24~0.43 | 1.00 | | 0.69 |
| 정지 RTF | 1.00 | 1.00 | 0.42~0.51 | |

- **fcl**: 드론 (메시 손가락 ↔ 볼록 조각) 은 Isaac 에 더 가깝지만, 박스 (메시 ↔ 기본 도형) 에서 좌우 손가락 힘이 비대칭이고 미끄러짐·떨림이 수십 배 → 쓰지 않음
- **dart**: 메시를 지원하지 않음. `[DARTCollisionDetector] Attempting to check for an unsupported shape pair: [BoxShape] - [MeshShape]. Returning false.`
  가 몇 분에 수십만 번 (상자-메시, 원통-상자, 상자-원통, 원통-원통) → 손가락이 박스를 통과해 끝까지 닫힘, 접촉 센서 0 개. 에러 로그 때문에 RTF 0.42~0.51
- **ode**: 자기 충돌을 켜면 RTF 0.4 (처음 비교, 2026-11-02)
- 파도 (gain 0.3) 의 스크립트 데모 접근 실패 (오차 52~54 mm) 는 검출기와 무관 (bullet·fcl 같음, 스크립트 제어기 한계)
- Bullet 의 드론 기울기·접촉 중 RTF 저하는 gap 으로 기록 (원인: 위 8 장)

## 9. 바람과 PX4 (2026-12-23, Gazebo 만)

### 드론에 부는 바람

launch 인자 `wind_speed`, `wind_direction`, `wind_gust` ([`waves.md`](waves.md) 6 장) 는 보트 (`vrx::USVWind`) 와 드론에 같이 분다.
`drone_wind:=false` 면 보트에만 분다 (드론 공기저항은 바람 없는 공기 기준, `MPC_THR_HOVER` 는 PX4 기본값).
bridge 가 VRX 바람 토픽 `/vrx/debug/wind/speed` (돌풍 포함), `/vrx/debug/wind/direction` 을 받아 추력 모델의 공기저항에 넣는다:
`F = R · (−D · Rᵀ (v − w))`, D = (0.5, 0.3, 0) 몸체 축 (Pegasus 값 그대로). 바람이 없으면 (토픽 값 0) 예전과 같다 (Isaac Sim 에는 바람 없음).
bridge 파라미터 `wind` (launch `drone_wind`) false = 드론에 바람 끔. 상태 JSON `wind` = 지금 드론이 받는 바람 (world x, y).

상태 JSON `px4_setpoint` = PX4 자신의 궤적 목표 (POSITION_TARGET_LOCAL_NED, commander 가 50 Hz 로 요청, world ENU):
`position` / `velocity` (PX4 가 안 쓰는 축은 None: Position 모드에서 스틱을 밀면 그 축은 속도만), `point` = 위치,
없으면 앞 점을 속도로 이어 간 값 (메시지마다), 그것도 없으면 추정 위치. Offboard 에서는 보낸 목표와 같고, 조종기
(`drone_motion:=rc`) 에서는 스틱을 놓으면 PX4 가 잡은 위치. `rl_policy_node` 가 조종기 비행 때 drone_pushed 기준으로 쓴다
([`rl_policy.md`](rl_policy.md) 5).
확인 (2026-12-23, 옆바람 5 m/s, 20 s): `drone_wind:=false` → 보트 떠밀림 10.8 cm/s, 드론 기울기 0.1°, hover 오차 0.02 m.
기본 (true) → 기울기 10.9°, hover 오차 0.08 m

- 기울기 (측정, 일정한 바람): 5 m/s 옆바람 (몸체 y, D 0.3) → 10.6 ~ 10.8°. 예상 atan(0.3·5 / (0.8·9.81)) = 11°.
  앞뒤 바람 (몸체 x, D 0.5): 3 m/s → 10.8° (예상 11°), 5 m/s → 17.7° (예상 18°)
- 이 공기저항 계수는 Pegasus 의 선형 값이다. 5 m/s 보다 센 바람에서는 맞는지 모른다 (실제 드론은 속도 제곱에 가까움)

### PX4 hover thrust (`drone_px4.yaml` `hover_thrust: model`)

바람 5 m/s 에서 드론이 목표점보다 **바람 아래쪽으로 평균 0.6 m** 에 머물렀다 (적분이 쌓이지 않음).
PX4 로그 (`vehicle_local_position_setpoint`) 를 보니 속도 목표가 −0.5 ~ −0.75 m/s 로 계속 남아 있었다.
원인은 PX4 위치 제어기의 anti-windup 이다. 수평 가속도 목표를 "추력 × g / `MPC_THR_HOVER`" 와 비교한다.
그런데 `MPC_THR_HOVER` 가 PX4 기본값 0.5 이고 이 드론의 실제 hover 추력은 0.379 다 (ω = √(m g / 4k) = 479 rad/s → u = (ω − 100) / 1000).
그래서 제어기가 수평 추력이 실제보다 작게 나온다고 계산한다. 이를 포화로 보고 적분을 멈춘다.
(hover thrust 추정기 `MPC_USE_HTE` 는 켜져 있지만 수직 축만 고친다.)

- 고침: **바람이 있는 실행에서만** 기체 값 `MPC_THR_HOVER` = 0.379 를 PX4 에 넣는다 (`px4_link.hover_throttle`, isaac_flight.yaml 의 질량·추력 상수·모터 매핑에서 계산).
  `wamv_arm.launch.py` 가 `wind_speed` / `wind_gust` (없으면 world 파일 값) 가 0 보다 크고 `drone_wind` 가 true 면 bridge 파라미터 `hover_thrust` 를 `model` 로, 아니면 `px4` 로 준다
- 결과 (5 m/s, 돌풍 1, 120 s, 정지 hover): 평균 오차 0.60 m → **0.12 m** (남은 것은 돌풍 2 s 주기 흔들림, 120 s 동안 쌓이는 오차 없음)
- 바람이 없으면 PX4 기본 0.5 (Isaac Sim 과 같은 동작: 수평 적분이 조금씩 새는 상태). 처음에는 늘 기체 값을 쓰게 했다.
  그랬더니 잔잔한 물에서 놓은 뒤 정착이 느려졌다 (5 s 뒤 앞뒤 4.8 cm, 전에는 1 cm 안팎). 그래서 파지 데모 접근이 시간 초과됐다.
  그래서 바람이 있을 때만 바꾼다. Isaac 에는 바람이 없어 이 문제가 드러나지 않았다
- 일정한 바람에서 정지 hover 오차: 앞뒤 3 m/s 0.07 m, 옆 5 m/s 0.08 m (RMS)
- 남은 문제: 몸체 앞뒤 방향 5 m/s (기울기 18°) 에서는 바람 아래로 **0.30 m 일정하게** 밀려 있고 60 s 동안 줄지 않는다.
  원인 확인 안 함. 추정: 추력이 회전 속도의 제곱이라 기울수록 PX4 의 선형 추력 가정과 달라지고, 수평 속도 적분의 anti-windup 이 계속 걸려 적분이 샌다.
  (돌풍을 넣으면 오차가 더 커진다. 돌풍은 목표 상황에 필요 없어 쓰지 않음, [`tag_follow.md`](tag_follow.md) 5 장)

### 태그 추종용 인터페이스 (bridge)

| 이름 | 종류 | 내용 |
|---|---|---|
| `/drone/px4/estimate` | `geometry_msgs/PoseStamped` (pub) | PX4 추정 자세 (LOCAL_POSITION_NED + ATTITUDE, ENU) 를 새 값이 올 때마다. 컴패니언 컴퓨터가 받는 것과 같음 |
| `/drone/px4/setpoint` | `std_msgs/String` JSON `{t, p, v, yaw}` (sub) | reference mode `follow` 에서만: 위치 p + 속도 앞먹임 v (+ 나이만큼 외삽, 최대 `follow_extrapolate` 0.3 s) + 방향. `follow_timeout` 0.5 s 동안 안 오면 마지막 목표에서 멈춤 |
| `/drone/px4/reference_cmd` | `"mode": "follow"`, `"yaw": rad` 추가 | follow = setpoint 를 따름 (처음 setpoint 전에는 p0). yaw = 방향 목표 (보트 방향 맞춤) |

PX4 Offboard 는 위치 + 속도 앞먹임 (`POS_VEL_YAW_MASK`) 으로 보낸다. EKF2 는 계속 world 기준 (모션캡처) 이고, 태그는 바깥 고리 (목표) 에만 쓴다.
