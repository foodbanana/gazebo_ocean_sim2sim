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
ros2 launch ocean_sim2sim_bringup wamv_arm.launch.py drone_motion:=follow follow_mode:=sweep    # 태그 기준으로 ±15 cm 를 0.10 m/s 로 왕복
ros2 launch ocean_sim2sim_bringup wamv_arm.launch.py drone_motion:=static drone_camera:=true    # world 고정 + 태그 관찰만 (드론은 안 움직임)
ros2 launch ocean_sim2sim_bringup wamv_arm.launch.py drone_motion:=follow wind_speed:=5 wind_direction:=1.5708 wind_gust:=1
ros2 run rqt_image_view rqt_image_view /drone/camera/image_raw
```

평가 (자기 headless sim 을 띄움, `~/ocean_sim2sim_reports/follow_eval/<시각>_<이름>/`):

```bash
ros2 run ocean_sim2sim_follow follow_eval.py run K1_follow --drone-motion follow --wind-speed 5 --wind-direction-deg 90 --wind-gust 1
ros2 run ocean_sim2sim_follow follow_eval.py run K1_static --wind-speed 5 --wind-direction-deg 90 --wind-gust 1 [--retry]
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
 scene_node ── /drone/follow/cmd (hold / sweep / observe / off, 오프셋) ──▶   4. 목표 = 태그 + R(태그 방향) · 오프셋, 속도 앞먹임 = 보트 속도
 px4_bridge_node ◀── /drone/px4/setpoint {t, p, v, yaw} ───────────────────────  (영상마다 + 30 Hz 타이머)
   reference mode follow: p + v · 나이 (최대 0.3 s), 속도 앞먹임 v, yaw → PX4 Offboard (위치 + 속도)
```

| 파일 | 내용 |
|---|---|
| `config/tag_follow.yaml` | 카메라 (장착 위치·각도·해상도·화각·잡음), 태그, 검출기, 필터, 따라가기 값 (값마다 이유 주석) |
| `ocean_sim2sim_follow/camera.py` | 카메라 프레임 (몸체 → 센서 → 광학), 내부 파라미터, 카메라 SDF, 태그 → world 변환 |
| `ocean_sim2sim_follow/tagfilter.py` | `TagFilter`: 상태 [x, y, yaw, vx, vy, r], 흰잡음 가속도 모델, Mahalanobis 게이트로 이상값 버림 |
| `ocean_sim2sim_follow/follow.py` | `Follower`: 모드 (off / observe / hold / sweep), 상태 (wait → follow → predict → hold), 따라잡기 속도 제한 |
| `scripts/tag_follow_node.py` | 위 셋을 묶은 ROS 노드. `/drone/follow/status` 에 영상마다 JSON (검출, 태그 자세, 필터, 상태, 처리 시간) |
| `scripts/follow_eval.py` | 평가: 보트 떠밀림, 드론 기울기·오차, 로봇 base 기준 드론 위치 (도달 범위 안 비율), 태그 검출 통계, 그림 |
| `scripts/check_follow.py` | sim 없이 검사 F1 ~ F4 (아래 6 장) |

바뀐 다른 패키지: `wamv_arm.launch.py` (인자, 카메라 달린 드론 모델 임시 파일, 카메라 브리지, 노드),
`scene_node` (follow 명령, 오프셋, 공중 시작 뒤 접근), `px4_bridge_node` (estimate, setpoint, reference mode follow, 바람),
`commander.py` (속도 앞먹임 `POS_VEL_YAW_MASK`, PX4 추정 자세 `estimate_R`). 자세한 것: [`drone_px4.md`](drone_px4.md) 3·9 장.

### 따라가기 규칙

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

## 4. 바람과 PX4 (요약)

- 바람 인자 `wind_speed` / `wind_direction` / `wind_gust`: 보트와 드론에 같이 분다 ([`waves.md`](waves.md) 6 장, [`drone_px4.md`](drone_px4.md) 9 장)
- PX4 가 바람 아래쪽으로 0.6 m 밀려 있던 문제: `MPC_THR_HOVER` 를 기체 값 0.379 로 넣어 고침 (0.6 → 0.12 m)
- 공중 시작 동안 보트가 떠밀린 만큼은 scene 의 접근 단계가 hover 점까지 데려간다 ([`drone_px4.md`](drone_px4.md) 3 장 7)

## 5. 결과

(아래 6·7 장)

## 6. 검사 (`check_follow.py`, sim 없음)

| 검사 | 내용 | 결과 (2026-12-23) |
|---|---|---|
| F1 | 카메라 사슬: 태그 → 카메라 → world 왕복 | 오차 1e-16 |
| F2 | 실제 태그 그림을 카메라 모델로 합성 영상에 그려 검출 (드론 자세 5 가지, ±18° 포함) | 최대 0.8 mm, 방향 0.04°, 기울기 0.34° |
| F3 | 필터: 떠밀림 + 회전 + 파도 흔들림 보트를 잡음 측정으로 | 위치 RMS 7.2 mm, 속도 2.5 cm/s, 회전 0.26°/s |
| F4a | hold: 10 s 뒤 목표 오차, 앞먹임 | 0.0 mm, 0.00 cm/s |
| F4b | sweep: ±0.15 m, 0.10 m/s | 맞음 |
| F4c | 태그 잃음: predict → hold → 다시 찾음 | 3.07 s predict, 3.73 s hold, 따라잡기 ≤ 0.5 m/s |
