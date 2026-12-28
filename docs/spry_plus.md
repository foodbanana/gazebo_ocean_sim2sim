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

## 4. 비행 (PX4) — 다음 단계

**지금 `flight.yaml` 의 추력 모델은 Isaac Lab 이 SPRY+ 를 날리는 값과 다르다.** drone_grasp_rl 에서 `flight.yaml` 은 12-23 03:17 에 만들어졌고,
Isaac 의 SPRY+ 비행값 (`tasks/grasp/drone_flight.py` `DRONE_FLIGHT["spry_plus"]`) 은 같은 날 11:00 에 생겼다.

| | `flight.yaml` (지금) | Isaac Lab `DRONE_FLIGHT["spry_plus"]` |
|---|---|---|
| 근거 | Iris 값 × 질량 / 0.8 kg | DALPROP 6045 (C_T 0.11, C_P 0.045), 추력 대 무게 2.5 가정 |
| 추력 상수 k | 8.10e−6 N/(rad/s)² | 1.84e−6 |
| 반토크 계수 c | 9.48e−7 N m/(rad/s)² (c/k = 0.117 m) | 1.83e−8 (c/k = 0.010 m) |
| 최대 회전 속도 | 1100 rad/s | 1589 rad/s |
| 호버 회전 속도 | 약 480 rad/s | 약 1005 rad/s |
| PX4 | 기본값 | `MPC_THR_HOVER` = 실제 호버 명령, `MPC_TKO_RAMP_T` 0, `MC_YAWRATE_MAX` 30°/s |

연결은 확인했다 (2026-12-28, 기본 launch = RB10 + `spry_plus_aruco`, `drone_motion:=static`, 잔잔한 물): PX4 브리지가
`spry_plus_aruco/flight.yaml` 을 읽고 (로터 위치 `CA_ROTORi_P*` ±82 / ±106 mm, 관성 비례 rate gain `MC_ROLLRATE_K` 0.193,
`MC_PITCHRATE_K` 0.196, `MC_YAWRATE_K` 0.108), 추력 7.45 N 에서 앵커를 놓고 날았다. 30 s 정지 호버 축마다 9–11 mm (표준편차), 기울기 최대 0.2°.
값이 Isaac 과 다르므로 PX4 로 날리는 sim2sim 은 이것을 맞춘 뒤에 한다.

## 5. 아직 안 한 것

- PX4 비행값 (4 장), hover 프리셋 (지금 v1 `small` / `mid` / `big`; Isaac v2 는 커리큘럼 단계별 드리프트 + 외란)
- RB10 + SPRY+ 의 드론 위치: Isaac v2 는 잡는 점 (`SPRY_GRASP_OFFSET`, 허리 아래) 을 `link0` 기준 x 0.45–0.65, z 0.70–0.80 상자에 둔다.
  지금 `rb10_1300e_rh_p12_interface.yaml` 의 `drone_pos_base` / 목표 격자는 임시값 (드론 원점 기준)
- v2 정책 노드 (손목 영상 → 마커 검출 → 드론 추정)
