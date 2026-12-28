# AprilTag 로 보트 따라가기 (Gazebo 만)

작성: 2026-12-23 · 패키지 `ocean_sim2sim_follow`

드론이 자기 카메라로 보트의 AprilTag 를 보고 보트에 대한 상대 위치를 지킨다.
보트가 바람·파도에 떠밀려도 드론이 팔이 닿는 범위 안에 머무는지 확인하려는 것이다.
또 움직이는 드론을 상대로 팔이 얼마나 잘 잡는지도 본다.
Isaac Sim 의 `follow_asset` (드론이 base 를 그대로 따라감) 에 해당하는 것을, 실제로 할 수 있는 방식 (드론 카메라 + 태그) 으로 만들었다.

- 드론의 위치 추정 (EKF2) 은 그대로 world 기준 (모션캡처) 이다. 태그는 바깥 고리 (PX4 목표점) 에만 쓴다
- 드론 카메라는 따라가기 센서다. 정책 입력이 아니다 (정책 입력은 손목 카메라뿐)
- 정책은 따라오는 드론으로 학습하지 않았다. Isaac 의 드론에는 바람도 없다

## 1. 실행

```bash
cd ~/vrx_ws && source /opt/ros/jazzy/setup.bash && source .venv/bin/activate && source install/setup.bash   # venv: pupil-apriltags (README)
ros2 launch ocean_sim2sim_bringup wamv_arm.launch.py drone_motion:=follow                       # 태그 기준 hover 점 지키기 (follow_mode hold)
ros2 launch ocean_sim2sim_bringup wamv_arm.launch.py drone_motion:=follow follow_mode:=sweep_y  # 보트 좌우로 ±15 cm 를 0.10 m/s 로 왕복 (옛 이름 sweep)
ros2 launch ocean_sim2sim_bringup wamv_arm.launch.py drone_motion:=follow follow_mode:=sweep_x  # 보트 앞뒤로 ±8 cm 를 0.10 m/s 로 왕복
ros2 launch ocean_sim2sim_bringup wamv_arm.launch.py drone_motion:=static drone_camera:=true    # world 고정 + 태그 관찰만 (드론은 안 움직임)
ros2 launch ocean_sim2sim_bringup wamv_arm.launch.py drone_motion:=follow wind_speed:=5 wind_direction:=1.5708
ros2 run rqt_image_view rqt_image_view /drone/camera/image_raw
```

평가 (자기 headless sim 을 띄움, `~/ocean_sim2sim_reports/follow_eval/<시각>_<이름>/`):

```bash
ros2 run ocean_sim2sim_follow follow_eval.py run K1_follow --drone-motion follow --wind-speed 5 --wind-direction-deg 90
ros2 run ocean_sim2sim_follow follow_eval.py run K1_static --wind-speed 5 --wind-direction-deg 90 [--retry]
ros2 run ocean_sim2sim_follow follow_eval.py run A_w5 --drone-mode none --wind-speed 5        # 보트만 (떠밀림)
ros2 run ocean_sim2sim_follow follow_eval.py table <폴더들>                                     # 비교 표
ros2 run ocean_sim2sim_follow check_follow.py                                                   # sim 없이 검사 6 개
```

## 2. 구조

```text
 Gazebo 드론 카메라 (640×480, 100°, 30 Hz) ── /drone/camera/image_raw ──▶ tag_follow_node.py (드론 컴패니언 컴퓨터 역할)
 px4_bridge_node ── /drone/px4/estimate (PX4 추정 자세) ──────────────────▶   1. AprilTag 검출 (pupil-apriltags, tag36h11 id 0, 0.20 m)
                                                                              2. 카메라 속 태그 → world 태그 (영상 시각의 PX4 추정 자세, 카메라 장착값)
                                                                              3. 보트 필터 (위치·방향·속도·회전 속도, 등속 칼만 필터)
 scene_node ── /drone/follow/cmd (hold / sweep_y / sweep_x / observe / off) ▶   4. 목표 = 태그 + R(태그 방향) · 오프셋, 속도 앞먹임 = 보트 속도
 px4_bridge_node ◀── /drone/px4/setpoint {t, p, v, yaw} ───────────────────────  (영상마다 + 30 Hz 타이머)
   reference mode follow: p + v · 나이 (최대 0.3 s), 속도 앞먹임 v, yaw → PX4 Offboard (위치 + 속도)
```

| 파일 | 내용 |
|---|---|
| `config/tag_follow.yaml` | 카메라 (장착 위치·각도·해상도·화각·잡음), 태그, 검출기, 필터, 따라가기 값 (값마다 이유 주석) |
| `ocean_sim2sim_follow/camera.py` | 카메라 프레임 (몸체 → 센서 → 광학), 내부 파라미터, 카메라 SDF, 태그 → world 변환 |
| `ocean_sim2sim_follow/tagfilter.py` | `TagFilter`: 상태 [x, y, yaw, vx, vy, r], 흰잡음 가속도 모델, Mahalanobis 게이트로 이상값 버림 |
| `ocean_sim2sim_follow/follow.py` | `Follower`: 모드 (off / observe / hold / sweep_y / sweep_x), 상태 (wait → follow → predict → hold), 따라잡기 속도 제한 |
| `scripts/tag_follow_node.py` | 위 셋을 묶은 ROS 노드. `/drone/follow/status` 에 영상마다 JSON (검출, 태그 자세, 필터, 상태, 처리 시간) |
| `scripts/follow_eval.py` | 평가: 보트 떠밀림, 드론 기울기·오차, 로봇 base 기준 드론 위치 (도달 범위 안 비율), 태그 검출 통계, 그림 |
| `scripts/check_follow.py` | sim 없이 검사 F1 ~ F4 (아래 6 장) |

바뀐 다른 패키지: `wamv_arm.launch.py` (인자, 카메라 달린 드론 모델 임시 파일, 카메라 브리지, 노드),
`scene_node` (follow 명령, 오프셋, 공중 시작 뒤 접근), `px4_bridge_node` (estimate, setpoint, reference mode follow, 바람),
`commander.py` (속도 앞먹임 `POS_VEL_YAW_MASK`, PX4 추정 자세 `estimate_R`). 자세한 것: [`drone_px4.md`](drone_px4.md) 3·9 장.

### 따라가기 규칙

모드 3 가지 (`follow_mode`, 2026-12-28):

| 모드 | 움직임 (보트 기준) | 설정 (`tag_follow.yaml` `follow`) |
|---|---|---|
| `hold` | hover 점을 지킴 (보트와 같은 속도) | |
| `sweep_y` (옛 이름 `sweep`) | hover 점을 중심으로 좌우 (태그 y) ±0.15 m 를 0.10 m/s 로 왕복 (한 번 6 s) | `sweep` |
| `sweep_x` | 앞뒤 (태그 x = 로봇 base 쪽 / 반대쪽) ±0.08 m 를 0.10 m/s 로 왕복 (한 번 3.2 s). 도달 범위가 x 0.45–0.65 m (hover 점 ±0.10) 라 진폭을 줄임 | `sweep_x` |

- 목표 xy = 태그 xy + Rz(태그 yaw) · 오프셋. yaw = 태그 yaw + (로봇 base yaw − 태그 yaw). z = world 고정 (따라가지 않음; 상하는 팔이 맞춤)
- 오프셋 = 에피소드 hover 점 (로봇 base 기준) 을 태그 판 기준으로 바꾼 것 (scene 이 URDF 고정 사슬로 계산해 보냄)
- 속도 앞먹임 = 필터의 보트 속도 + 회전 속도 × 오프셋
- 처음: 검출 5 번 (`n_init`) 까지 기다림 (bridge 는 hover 점 유지). 그 뒤 따라잡기는 앞먹임 위에 최대 0.3 m/s (`slew_speed`)
- 태그를 잃으면: 0.1 s 뒤부터 필터 예측으로 계속 (predict), 0.75 s (`predict_timeout`) 뒤 world 정지 (hold, 속도 0)
- 2 s (`reinit_after`) 넘게 잃었으면 다음 검출에서 필터를 새로 시작
- 노드가 멈추면: bridge 가 0.5 s 동안 setpoint 를 못 받고 마지막 목표에서 멈춤

### 프레임 (확인한 것)

- Gazebo 카메라 센서 프레임: x 앞, y 왼쪽, z 위. 광학 프레임 (x 오른쪽, y 아래, z 앞) 으로 `R_SENSOR_OPTICAL` 로 바꿈
- pupil-apriltags 의 태그 프레임은 문서 ("x 오른쪽, y 아래") 와 180° 다르다. 측정값: 태그 x = 판 +y, 태그 y = 판 +x, 태그 z = 판 −z.
  `R_PLATE_TAG = [[0,1,0],[1,0,0],[0,0,-1]]` (합성 영상으로 확인, F2; sim 에서 실제 태그 자세와 비교, 5 장)

## 3. 카메라와 태그 자리 (측정해서 정함)

요청은 "드론 카메라를 수직에서 50° 뒤쪽 아래로 기울여 태그를 본다" 였다. 태그는 처음에 로봇 base 뒤 갑판 위 (−0.45, 0) 에 있었다.
드론 위치 9 곳 (도달 범위 x 0.45 / 0.55 / 0.65, y −0.2 / 0 / 0.2, z 0.70 ~ 0.80) 에서 3 s 씩 검출률을 쟀다 (잔잔한 물, 정지 hover).

| 카메라 | 태그 자리 (로봇 base 기준) | 결과 |
|---|---|---|
| 뒤 50° | (−0.45, 0) 갑판 위 (처음 자리) | 9 곳 중 6 곳 0 % (팔이 시선 사이) |
| 뒤 50° | (−0.45, −0.30) | y +0.2 쪽 3 곳 0 % |
| 뒤 50° | (−0.45, +0.30) | y 0 / −0.2 쪽 6 곳 0 % |
| 뒤 50° | (−0.45, −0.45) | y +0.2 쪽 3 곳 0 % |
| 앞 40° | (1.20, 0) | 9 곳 100 %. 하지만 갑판 밖 (갑판 앞 끝 x 0.925): 공중에 뜬 판 |
| 앞 20° | (0.78, 0) 갑판 앞 끝 | 9 곳 100 % (팔이 처음 자세일 때). **시작 자세 (그리퍼가 드론 아래) 에서는 그리퍼가 가림**: 바람 속 추종 검출률 46 % |
| **앞 30°, 화각 100°** | **(0.90, 0, 0.40) 받침대 위** | 시작 자세에서 11 곳 100 % (35° 로 잼), 바람 5 m/s 추종 93 % |

- 뒤쪽: 팔이 로봇 base 에서 드론 쪽으로 올라오므로 드론에서 뒤를 보는 시선은 늘 팔을 지난다
- 앞쪽 아래: 시작 자세의 그리퍼는 로봇 base (0.62, 0, 0.3 ~ 0.53) 에 있다. 드론이 x 0.45 ~ 0.55 이면 카메라 바로 밑이다.
  거의 수직인 시선 (갑판 위 태그) 은 그리퍼에 막힌다. 태그를 0.40 m 받침대 위에 올리면 시선이 19 ~ 55° 로 눕는다. 그러면 그리퍼 위로 지나간다
- 카메라 기울기 30°: 가운데 hover 점에서 태그가 영상 가운데에 온다
- 화각을 90° 에서 100° 로 넓혔다 (세로 74° → 84°). 바람 5 m/s 에서 드론이 앞뒤로 ±18° 기울어도 태그가 영상 안에 남는다 (90° 는 −18° 에서 놓침, F2)
- 손목 카메라 (시작 자세) 에는 태그가 보이지 않는다 (11 곳 확인). 그래서 정책 입력 영상은 그대로다
- 남는 한계: 잡기 마지막 순간에는 손가락이 드론을 감싸 카메라 앞을 가릴 수 있다. 그러면 필터 예측 0.75 s 뒤 world 정지가 된다.
  도달 범위 구석 (x 0.45, z 0.70) 에서 드론이 크게 기울면 태그가 영상 가장자리로 나갈 수 있다

태그 판: [`apriltag.md`](apriltag.md). 카메라: `tag_follow.yaml` camera (드론 몸체 앞 (0.12, 0, −0.03), 앞으로 30°, 640 × 480, 100°, 30 Hz, 화소 잡음 0.007).
짐벌 없이 드론 몸체에 고정. 겉모양: 30 × 30 × 24 mm 상자 + 렌즈 (`camera.visual`, visual 만 있어 질량·충돌 없음,
광학 중심 뒤에 있어 자기 영상에는 안 보임). Isaac Sim 드론에는 없으므로 드론 카메라를 켜면 손목 영상의 드론 모습이 조금 다르다.

## 4. 바람과 PX4 (요약)

- 바람 인자 `wind_speed` / `wind_direction` / `wind_gust`: 보트와 드론에 같이 분다. `drone_wind:=false` (follow_eval `--no-drone-wind`) 면 보트에만 ([`waves.md`](waves.md) 6 장, [`drone_px4.md`](drone_px4.md) 9 장)
- PX4 가 바람 아래쪽으로 0.6 m 밀려 있던 문제: 바람이 있을 때만 `MPC_THR_HOVER` 를 기체 값 0.379 로 넣어 고침 (0.6 → 0.12 m; 바람이 없으면 Isaac 과 같은 PX4 기본값)
- 공중 시작 동안 보트가 떠밀린 만큼은 scene 의 접근 단계가 hover 점까지 데려간다 ([`drone_px4.md`](drone_px4.md) 3 장 7)

## 5. 결과 (2026-12-23, `follow_eval.py`, 60 s, hover 점 로봇 base (0.55, 0, 0.75), 돌풍 없음)

보고서: `~/ocean_sim2sim_reports/follow_eval/batch_20261223_nogust/` (K1, K2), `.../batch_20261223/` (K3, 돌풍 있는 예전 K1·K2).
"도달 범위" = Isaac `drone_targets_base` (x 0.45 ~ 0.65, y ±0.2, z 0.70 ~ 0.80), 로봇 base (수평) 기준.
knocked = PX4 목표에서 0.10 m 넘게 벗어난 적이 있음 (drone_grasp_rl `drone_knocked`), 그 시간 비율도 같이 적음.
static = world 고정 hover, retry = 도달 범위를 벗어나면 hover 점을 지금 보트 기준으로 다시 옮김 (사람이 다시 놓는 것과 같음).
바람은 일정한 바람만 쓴다 (돌풍 `wind_gust` 0, 기본값). 돌풍은 목표 상황에 필요 없다고 정함.

### K1: 잔잔한 물, 옆바람 5 m/s (→ +y)

| | static | static + retry | follow hold | follow sweep |
|---|---|---|---|---|
| 도달 범위 안 (xy) | 4.4 % | 40.1 % | **100 %** | 82.6 % |
| 처음 벗어난 때 | 2.7 s | 2.6 s | 벗어나지 않음 | 1.8 s |
| 다시 놓기 | 0 | 19 번 | 0 | 0 |
| 보트 기준 오차 RMS / 최대 | 3.68 / 6.41 m | 0.22 / 0.32 m | 0.07 / 0.09 m | 0.10 / 0.18 m |
| PX4 목표 오차 RMS / 최대 | 0.08 / 0.12 m | 0.12 / 0.29 m | 0.07 / 0.10 m | 0.10 / 0.19 m |
| knocked (시간 비율) | 예 (6 %) | 예 (39 %) | 아니오 | 예 (43 %) |
| 기울기 평균 / 최대 | 10.8 / 12.0° | 10.6 / 12.1° | 10.6 / 11.0° | 10.6 / 13.2° |
| 드론 속도·가속도 최대 | 0.10 m/s, 0.21 m/s² | 0.24, 0.60 | 0.13, 0.17 | 0.27, 0.45 |
| 태그 검출 / 가장 긴 끊김 | | | 100 % / 0 s | 84.3 % / 1.2 s |
| 태그 측정 잡음 (x, y 표준편차) / 필터 오차 | | | 2.2, 2.3 mm / 3.9 mm | 2.2, 4.4 mm / 5.9 mm |

### K2: 파도 gain 0.3 (→ 0°) + 뒷바람 3 m/s (→ +x, 뱃머리 쪽)

| | static | static + retry | follow hold | follow sweep |
|---|---|---|---|---|
| 도달 범위 안 xy | 7.1 % | 79.7 % | **93.4 %** | **95.1 %** |
| 처음 벗어난 때 | 4.3 s | 5.0 s | 18.3 s | 2.8 s |
| 다시 놓기 | 0 | 12 번 | 0 | 0 |
| 보트 기준 오차 RMS / 최대 | 1.32 / 2.33 m | 0.08 / 0.13 m | 0.07 / 0.11 m | 0.10 / 0.14 m |
| PX4 목표 오차 RMS / 최대 | 0.07 / 0.10 m | 0.07 / 0.11 m | 0.07 / 0.11 m | 0.10 / 0.13 m |
| knocked (시간 비율) | 아니오 | 예 (10 %) | 예 (5 %) | 예 (41 %) |
| 태그 검출 / 가장 긴 끊김 | | | 100 % / 0 s | 99.6 % / 0.2 s |

(참고, 돌풍을 넣었던 첫 측정: K1 + 돌풍 1 m/s → follow hold 91.8 %, sweep 80.8 %, retry 40.5 %, static 4.0 %.
K2 + 돌풍 0.5 m/s → follow 58 %, retry 58 %, static 11 %. 돌풍이 있으면 드론이 앞뒤로 ±0.1 ~ 0.25 m 흔들리고, 앞으로 밀려 태그 위를 지나가 검출이 74 % 로 떨어졌다)

### K3: 파도 gain 0.3 (→ 0°) 만

| | static | follow hold |
|---|---|---|
| 도달 범위 안 xy / xyz | 52.2 / 37.0 % | **100 / 67.6 %** |
| 보트 기준 오차 RMS / 최대 | 0.10 / 0.18 m | 0.02 / 0.04 m |
| 처음 벗어난 때 | 10.0 s | 벗어나지 않음 |
| 태그 검출 | | 100 % |

### SPRY+ 와 sweep_x (2026-12-28, K1 조건)

RB10 + SPRY+ (`follow_eval.py --arm rb10`): hold 100 %, sweep_y 83.3 %, sweep_x 100 % (도달 범위 안 xy). Iris sweep_x 100 %.
Iris 와 거의 같다. 표: [`spry_plus.md`](spry_plus.md) 4 장.

### 스크립트 파지 데모로 본 팔 (grasp_demo success, 옆바람 3 m/s 돌풍 없음, 잔잔한 물)

`grasp_demo.py --case success` (도달 기준 1.5 mm·0.5°, Isaac 고정 테이블 값), 보고서 `~/ocean_sim2sim_reports/follow_eval/grasp_cmp_20261223/`.

| | world 고정 hover | 태그 추종 |
|---|---|---|
| 결과 | 0/4 | 0/3 (4 번째는 리셋 실패) |
| 실패 단계 | S1 pregrasp: 드론이 이미 손 밖 (오차 544 ~ 547 mm, 보트가 4 cm/s 로 떠밀림) | S2 approach: 드론 밑 6 ~ 8 cm 까지 따라감 (오차 61 ~ 77 mm) |

- 추종하면 드론이 팔 앞에 남아 있어 pregrasp 까지는 간다. 고정 hover 는 리셋 뒤 약 14 s 면 손 밖으로 나간다
- 추종에서도 데모가 끝나지 않는 것은 데모 쪽 한계다. 마지막 3 cm 는 목표를 world 에 고정하는데 드론은 보트와 같이 4 cm/s 로 움직인다.
  그리고 팔은 명령을 60 ~ 100 ms 늦게 따라간다. [`grasp_demo.md`](grasp_demo.md) 의 "PX4 드론, 파도" 와 같은 결론이다 (움직이는 목표는 정책으로 평가)
- 4 번째 리셋: 팔이 init_pose 에 못 감 (wrist_3 0.066 rad). 접근 실패 직후 손이 드론 바로 밑에 있었다. 1 번만 봤고 원인은 확인하지 않음

### 정리

- 세 조건 모두 태그 추종이 드론을 팔 도달 범위 안에 붙잡아 둔다 (옆바람 100 %, 파도 + 뒷바람 93 %, 파도만 100 %).
  world 고정은 몇 초 안에 벗어난다 (4 %, 7 %, 52 %). 다시 놓기 (retry) 는 40 ~ 80 % 이고, 60 s 에 12 ~ 19 번을 옮겨야 한다
- sweep (y 방향 ±15 cm 왕복) 은 왕복 끝이 도달 범위 (y ±0.2 m) 끝에서 5 cm 안쪽이라, PX4 오차가 더해지면 벗어난다 (83 ~ 95 %)
- z 는 따라가지 않으므로 (요청대로 world 고정) 파도가 있으면 상하 움직임 때문에 xyz 비율이 xy 보다 낮다 (K3 68 %).
  이 부분은 팔이 맞춰야 한다 (Isaac `follow_z` false 와 같음)
- 드론 기울기: 옆 5 m/s → 10.6 ~ 10.8°, 앞뒤 3 m/s → 10.7 ~ 10.8°, 앞뒤 5 m/s → 17.7°. 요청의 예상 (3 m/s 11°, 5 m/s 18°) 과 맞다
- PX4 정지 hover 오차 (world, RMS): 앞뒤 3 m/s 0.07 m, 옆 5 m/s 0.08 m.
  **앞뒤 5 m/s 는 바람 아래로 0.30 m 일정하게 밀려 있다** (60 s 동안 0.29 ~ 0.31 m, 줄지 않음; 추정 위치와 참값 차이 7 mm 라 추정 문제는 아님).
  원인은 확인하지 않았다. 추정: PX4 수평 속도 적분의 anti-windup 이 계속 걸려 적분이 새는 것 (추력이 회전 속도의 제곱이라 기울수록 PX4 가 가정한 추력과 달라짐)
- 태그 측정: 0.35 ~ 0.5 m 거리에서 축마다 잡음 2 ~ 4 mm, 치우침 2 mm 이하, 방향 0.1°. 필터 출력 3 ~ 6 mm. 영상에서 setpoint 까지 15 ms, 검출 13 ~ 15 ms

## 6. Isaac `follow_asset` 과 다른 점

| | Isaac Sim `follow_asset` (drone_grasp_rl `drone_control.py`) | Gazebo 태그 추종 |
|---|---|---|
| 보트 자세를 얻는 곳 | 시뮬레이터의 base 자세 (참값) | 드론 카메라의 태그 검출 (30 Hz) + 칼만 필터 |
| 지연 | 0.1 s 고정 | 영상 → setpoint 15 ms. 영상 시각의 PX4 추정 자세로 변환하고, 필터 예측으로 지금 값을 씀 |
| 잡음 | xy 2 mm (정규분포) | 측정 2 ~ 4 mm (축마다), 필터 출력 3 ~ 6 mm. hold 에서는 태그를 잃지 않음, sweep 은 잃는 때가 있음 (K1 16 %, K2 0.4 %) |
| 목표 움직임 | 목표 이동량을 gain 2.0 으로 따라감, 속도 ≤ 0.5 m/s, 가속도 ≤ 1 m/s² | 목표 = 필터 위치 + 오프셋 그대로, 속도 앞먹임. 따라잡기 (시작·hold 뒤) 만 앞먹임 위로 ≤ 0.3 m/s. 가속도 제한 없음 (PX4 위치 P 0.95 + 속도 고리) |
| 측정된 드론 속도·가속도 최대 | (≤ 0.5 m/s, ≤ 1 m/s²) | hold 0.13 m/s, 0.17 m/s²; sweep 0.27 m/s, 0.47 m/s² |
| z | 따라가지 않음 | 따라가지 않음 |
| yaw | base yaw 변화만큼 목표를 돌림 | 태그 yaw + 오프셋, 회전 속도 앞먹임 |
| 태그를 잃으면 | 없음 | 0.75 s 예측, 그 뒤 world 정지 |
| 바람 | 없음 | 보트·드론에 같은 일정한 바람 (드론 기울기 11 ~ 18°) |
| 드론 위치 오차 | 지연·잡음·제한에서 | 바람 속 PX4 위치 제어 (hold 0.07 m RMS; 앞뒤 5 m/s 는 0.30 m 일정하게 밀림) |

정책은 따라오는 드론으로 학습하지 않았다. Gazebo 드론은 바람 속에서 보트 기준 0.07 m (RMS) 안팎 어긋나 있다 (Isaac 은 잡음 2 mm + 지연 0.1 s).

## 7. 검사 (`check_follow.py`, sim 없음)

| 검사 | 내용 | 결과 (2026-12-23) |
|---|---|---|
| F1 | 카메라 사슬: 태그 → 카메라 → world 왕복 | 오차 1e-16 |
| F2 | 실제 태그 그림을 카메라 모델로 합성 영상에 그려 검출 (드론 자세 5 가지, ±18° 포함) | 최대 0.8 mm, 방향 0.04°, 기울기 0.34° |
| F3 | 필터: 떠밀림 + 회전 + 파도 흔들림 보트를 잡음 측정으로 | 위치 RMS 7.2 mm, 속도 2.5 cm/s, 회전 0.26°/s |
| F4a | hold: 10 s 뒤 목표 오차, 앞먹임 | 0.0 mm, 0.00 cm/s |
| F4b | sweep (sweep_y): ±0.15 m, 0.10 m/s | 맞음 |
| F4d | sweep_x: 설정값 ±0.08 m, 0.10 m/s, y 그대로 (2026-12-28) | 맞음 |
| F4c | 태그 잃음: predict → hold → 다시 찾음 | 3.07 s predict, 3.73 s hold, 따라잡기 ≤ 0.5 m/s |
