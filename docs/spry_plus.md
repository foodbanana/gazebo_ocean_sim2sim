# SwellPro SPRY+ 드론 (`drone:=spry_plus`, `drone:=spry_plus_aruco`)

작성: 2026-12-28 · 패키지 `ocean_sim2sim_gazebo` (모델), `ocean_sim2sim_bringup` (launch 인자)

Isaac Lab v2 과제 (drone_grasp_rl `tasks/grasp_v2`: RB10-1300E 가 호버링하는 SPRY+ 를 아래에서 잡음) 의 드론이다.
모델 두 개:

| 모델 | 내용 | Isaac Lab |
|---|---|---|
| `spry_plus` | SPRY+ (실측·사진으로 만든 모양, 0.758 kg) | `SPRY_PLUS_CFG` (`spry_plus.usda`) |
| `spry_plus_aruco` | 같은 드론 + 몸체 아래 ArUco 스티커 (DICT_4X4_50 id 0, 흰 여백 포함 40 mm, 검은 사각 30 mm) | `SPRY_PLUS_ARUCO_CFG` (`spry_plus_aruco.usda`) |

## 1. 실행

```bash
ros2 launch ocean_sim2sim_bringup wamv_arm.launch.py                          # arm rb10 -> spry_plus_aruco (기본)
ros2 launch ocean_sim2sim_bringup wamv_arm.launch.py drone:=spry_plus         # 마커 없는 SPRY+
ros2 launch ocean_sim2sim_bringup wamv_arm.launch.py arm:=ur5                 # arm ur5 -> iris (예전 그대로)
ros2 launch ocean_sim2sim_bringup wamv_arm.launch.py drone_mode:=fixed        # PX4 없이 world 고정
```

`drone` 인자 하나가 scene 이 띄우는 모델, PX4 브리지가 읽는 비행 파일 (`flight.yaml`), 태그 추종 카메라를 붙일 모델,
공중 시작에서 앵커를 놓는 추력 (= 질량 × g) 을 같이 정한다. 비우면 팔 프리셋의 드론 (`rb10` → `spry_plus_aruco`,
`ur5` → `iris`; 사용자 결정 2026-12-28).

## 2. 출처와 가져오기

drone_grasp_rl 이 Isaac Lab USD 에서 만든 gz-sim 모델 (`scripts/build_drone_sdf.py`, `assets/data/drones/spry_plus/gazebo/`) 을
**파일 그대로** 복사했다. 이 저장소만으로 실행된다 (drone_grasp_rl 을 참조하지 않음).

```bash
python3 ocean_sim2sim_gazebo/scripts/import_isaac_drones.py --source ~/isaaclab_ws/drone_grasp_rl          # 복사
python3 ocean_sim2sim_gazebo/scripts/import_isaac_drones.py --source ~/isaaclab_ws/drone_grasp_rl --check  # 비교만
python3 ocean_sim2sim_gazebo/scripts/check_drone_models.py                                                 # 확인 (3 장)
```

- 각 폴더에 `SOURCE.md` (원본 경로·커밋·라이선스) 와 `SOURCE_README.md` (drone_grasp_rl 의 드론 README 그대로) 를 더한다
- 처음 복사: drone_grasp_rl `feat/grasp-task @ 7abe76f`
- 라이선스: 사용자 본인 모델 (제3자 형상 없음), **Apache-2.0** 으로 공개 (사용자 결정 2026-12-28)
- 모델 파일은 고치지 않는다. drone_grasp_rl 에서 모델이 바뀌면 다시 가져온다

구조는 `iris_075` 와 같다: 링크 `body` + `rotor0..3` (회전 관절 `rotorN_joint`, PX4 quad-x 순서), 플러그인 DetachableJoint
(`drone_anchor`, `/drone/attach`, `/drone/detach`, `/drone/state`), DroneLockstep (PX4 브리지, 포트 4570), OdometryPublisher
(`/drone/odometry`), 모든 링크 접촉 센서 (`/drone/contacts`). 그래서 scene, PX4 브리지, 태그 추종이 코드 변경 없이 쓴다.

| | SPRY+ | Iris 0.75 (`iris_075`) |
|---|---|---|
| 질량 | 0.758 kg (body 0.742 + 로터 4 g × 4) | 0.8 kg |
| 모터 위치 | (±82, ±106) mm, 대각 268 mm | 대각 약 0.38 m |
| 충돌 | convex hull 52 개 (STL), 마찰 1.0, 로터는 프로펠러 원판 (반지름 76.2 mm, 두께 10 mm) | PhysX hull 32 개 + 프로펠러 hull, 마찰 0.6 |
| 크기 (충돌) | x −114..118, y −126..126, z −49..37 mm | x −107..117, z −50..35 mm |
| 잡는 곳 | 허리 (x −20..12 mm, 폭 58 mm), 밑면은 바닥에서 22 mm | 빨간 테이프 |
| 마커 프레임 | `aruco_0_frame` (OpenCV 마커 프레임: x = body +y, y = body +x, z = body −z), body z −25.9 mm | 없음 |

마커는 휘어 붙어 있다 (밑면이 ±11.3 mm 만 평평). 그래서 검은 꼭짓점 4 개는 **29.67 (마커 x, 현) × 30.00 (마커 y) mm 직사각형**이다.
solvePnP 에는 이 꼭짓점을 준다 (`SOLVEPNP_IPPE`). 30 mm 정사각형으로 주면 20–40 cm 에서 2–4 mm 더 틀린다 (drone_grasp_rl README).

## 3. 확인 (2026-12-28)

### `check_drone_models.py` (ROS 없음, 자기 gz-sim, 12/12 PASS)

| 검사 | 결과 | 기준 |
|---|---|---|
| `gz sdf -k` | 두 모델 Valid | |
| 바닥에 놓기 (0.15 m 에서 떨굼, DART + Bullet 240 Hz, 30 s) | 원점 49.0 mm, roll 0.01°, pitch 0.00° (두 모델) | Isaac Lab 49.0 mm, 수평 (±1 mm, ±0.3°) |
| ArUco 렌더 (손목 카메라 내부값 640×480, hfov 79.3°) 8 시점: 바로 아래 0.15 / 0.20 / 0.25 m, 30° 기울여 앞·옆·뒤·옆, 45° 앞 | 모두 id 0 검출. 검출 꼭짓점과 모델 꼭짓점 투영 차이 평균 0.37–0.61 px, 최대 0.70 px | 평균 < 1 px, 최대 < 1.5 px |
| 45° 옆 (휜 방향을 가로질러 봄, 참고만) | id 0 검출, 꼭짓점 평균 1.29 px, 최대 2.96 px | 휜 모서리가 영상에서 곡선이라 직선으로 찾은 꼭짓점이 벗어남 (실물도 같음) |

- 꼭짓점이 맞으면 텍스처, 방향 (영상 위 = 드론 앞; 90° 돌아가 있으면 꼭짓점이 한 변 길이만큼 틀림), `aruco_0_frame` 이 맞다
- solvePnP 자세 오차는 참고로 출력한다: 바로 아래에서는 마커 하나의 기울기가 잘 정해지지 않아 4–6° (방법의 한계), 30–45° 에서는 0.0–0.4°.
  위치는 1.0–2.5 mm

### 전체 장면 (RB10 + `spry_plus_aruco`, `drone_mode:=fixed`, `empty_ocean_calm`)

- 기본 launch (인자 없이 arm rb10) 에서 `spry_plus_aruco` 가 뜸. `/sim/reset` 4/4 성공, protective stop 없음
- 손목 영상에 SPRY+ 가 보임. 지금 드론 목표 위치 (`drone_pos_base` 격자, UR5 / Iris 때 값) 에서는 드론이 영상 가장자리라
  마커가 잘리거나 영상 밖이다 (5 장)

### 태그 추종 카메라 (`tag_follow.yaml` `camera`)

Iris 와 같은 장착값 (body (0.12, 0, −0.03) m, 아래에서 앞으로 30°) 그대로 쓴다. 두 드론의 앞 끝이 거의 같다 (x 0.118 / 0.117 m).
렌더로 확인: SPRY+ 몸체가 카메라 영상에 들어오지 않음 (Iris 와 같은 영상), 카메라 상자는 코 바로 앞.

## 4. 비행 (PX4, 2026-12-28)

### 비행값 = Isaac Lab 과 같음

처음 가져온 `flight.yaml` (drone_grasp_rl 7abe76f) 은 Isaac 이 SPRY+ 를 날리는 값보다 먼저 만들어진 추정 (Iris 값 × 질량 / 0.8 kg) 이었다.
사용자가 Isaac 세션에서 `build_drone_sdf.py` 가 `DRONE_FLIGHT` 를 `use_drone()` 처럼 써서 `flight.yaml` 을 만들게 고쳤고 (drone_grasp_rl 573e6bc),
그것을 다시 가져왔다 (모델·메시는 같고 `flight.yaml` 만 바뀜).

| | 처음 (7abe76f) | 지금 (573e6bc) = Isaac `DRONE_FLIGHT["spry_plus"]` |
|---|---|---|
| 근거 | Iris 값 × 질량 / 0.8 kg | DALPROP 6045 (C_T 0.11, C_P 0.045), 추력 대 무게 2.5 가정 (**추정**, 실측 전) |
| 추력 상수 k | 8.10e−6 N/(rad/s)² | 1.84e−6 |
| 반토크 계수 c | 9.48e−7 N m/(rad/s)² (c/k = 0.117 m) | 1.83e−8 (c/k = 0.010 m) |
| 최대 / 호버 회전 속도 | 1100 / 약 480 rad/s | 1589 / 1005 rad/s (모터 명령 0.608) |
| 모터 매핑 | ω = 1000 u + 100 | ω = 1488.7 u + 100 |
| PX4 (`px4.params`) | 기본값 | `MPC_THR_HOVER` 0.608, `MPC_TKO_RAMP_T` 0, `MC_YAWRATE_MAX` 30°/s |

PX4 브리지 (`px4_link.airframe_params`) 의 rate gain 을 drone_grasp_rl 의 새 식으로 바꿨다: 관성·팔 길이에 더해 호버 근처 모터 명령당 추력·반토크 변화
(`2 k ω_hover s`, `2 c ω_hover s`, `flight.yaml` `reference_hover_thrust_slope` / `reference_hover_moment_slope` 기준) 로 나눈다.
SPRY+ `MC_ROLLRATE_K` 0.2863, `MC_PITCHRATE_K` 0.2911, `MC_YAWRATE_K` 1.9003 (손 계산한 Isaac 식과 같음). 키가 없는 Iris 비행 파일은 예전 식 그대로
(0.2456, 0.1484, 0.1484, 바뀌지 않음 확인).

### `check_px4.py` (Isaac `check_px4.py` 의 Gazebo 판, 잔잔한 물, 자기 headless sim)

```bash
ros2 run ocean_sim2sim_drone check_px4.py                      # arm rb10 -> spry_plus_aruco
ros2 run ocean_sim2sim_drone check_px4.py --arm ur5            # iris
```

| | SPRY+ (Gazebo) | Iris (Gazebo) | Isaac Lab (fde9169) |
|---|---|---|---|
| 공중 시작: 앵커 놓기까지 (arm 뒤) | **1.0 s** (전: 5.4 s, PX4 기본 hover 0.5 + 이륙 램프) | 5.5 s | (바닥 이륙, ready 7 s / Iris 19 s) |
| 놓을 때 추력 / 무게 | 7.8–8.0 N / 7.44 N | 7.86 N / 7.85 N | |
| 정지 호버 30 s: 목표까지 RMS | **17.3–17.5 mm** (축 9 / 8 / 12) | 20.9 mm | SPRY+ 15–18 mm, Iris 19–21 mm |
| 기울기 평균 / 최대 | 0.08 / 0.20–0.24° | 0.09 / 0.26° | 0.25° |
| 프리셋 small / mid / big 추종 RMS (첫 1 s 뺌, 참고) | 29 / 39 / 47 mm | 33 / 29 / 50 mm | (출력만) |
| goto 5 cm (CLI) | 0.8–1.6 s 에 2 cm 안 | 0.8 s | 통과 |
| reset (공중 시작 다시) | 성공, 30 s sim, 뒤 10 s RMS 11.5 mm | 성공, 34 s | 통과 |
| 모터 정지 1 s → reset | 다시 낢, 뒤 5 s RMS 6.6 mm | 다시 낢 | 통과 |

보고서: `~/ocean_sim2sim_reports/check_px4/20261228_123656_rb10_default/`, `20261228_123155_ur5_default/`.
반토크가 작아 (c/k 1 %) yaw 는 느리다 (PX4 yaw 속도 30°/s 제한, Isaac 과 같음).

### 태그 추종 (K1: 잔잔한 물, 옆바람 5 m/s, 60 s, `follow_eval.py --arm rb10`)

[`tag_follow.md`](tag_follow.md) 5 장의 Iris 결과와 같은 조건. hover 점 = 로봇 base (`link0`) 기준 (0.55, 0, 0.75).

| | SPRY+ hold | SPRY+ sweep_y | SPRY+ sweep_x | Iris sweep_x | (Iris hold / sweep, 12-23) |
|---|---|---|---|---|---|
| 도달 범위 안 (xy) | **100 %** | 83.3 % | **100 %** | 100 % | 100 / 82.6 % |
| 보트 기준 오차 RMS / 최대 | 0.074 / 0.096 m | 0.095 / 0.178 m | 0.089 / 0.124 m | 0.088 / 0.114 m | 0.07 / 0.09, 0.10 / 0.18 m |
| knocked 시간 비율 | 2.6 % | 41.6 % | 19.1 % | 12.9 % | 0, 43 % |
| 기울기 평균 / 최대 | 11.2 / 11.3° | 11.2 / 13.5° | 11.2 / 11.6° | 10.7 / 11.1° | 10.6 / 11.0° |
| 태그 검출 / 가장 긴 끊김 | 100 % / 0 s | 84.6 % / 1.2 s | 100 % / 0 s | 100 % / 0 s | 100 %, 84.3 % / 1.2 s |

- SPRY+ 는 Iris 와 거의 같게 따라간다. 기울기가 0.5° 큰 것은 가벼워서 (0.758 kg; 예상 atan(0.3·5 / (0.758·9.81)) = 11.4°)
- sweep_y 가 범위를 벗어나는 것도 Iris 와 같다 (왕복 끝 ±0.15 m + PX4 오차가 ±0.2 m 를 넘음, 왕복 끝에서 태그를 잠깐 잃음)
- sweep_x (±0.08 m) 는 범위 안 100 %, 태그도 잃지 않음
- 보고서: `~/ocean_sim2sim_reports/follow_eval/batch_20261228_spry/`

## 5. 아직 안 한 것

- 실측 비행값: 무게·무게중심·추력 계수가 측정되면 drone_grasp_rl `DRONE_FLIGHT` → `build_drone_sdf.py` → `import_isaac_drones.py` → `check_px4.py`
- RB10 + SPRY+ 의 드론 위치: Isaac v2 는 잡는 점 (`SPRY_GRASP_OFFSET`, 허리 아래) 을 `link0` 기준 x 0.45–0.65, z 0.70–0.80 상자에 둔다.
  지금 `rb10_1300e_rh_p12_interface.yaml` 의 `drone_pos_base` / 목표 격자는 임시값 (드론 원점 기준)
- v2 정책 노드 (손목 영상 → 마커 검출 → 드론 추정)
- hover 프리셋 값은 Isaac v2 커리큘럼 (C0 static, C1 small, C2 mid, C3–C4 big; `drone_control.HOVER_PRESETS`) 과 같다. C4 의 돌발 외란 (gust 사건) 은 없음
