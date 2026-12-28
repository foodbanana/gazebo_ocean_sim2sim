# 드론 시작 위치 (RB10 평가)

정책을 여러 위치에서 돌려 보기 위한 드론 시작 위치. 대부분은 팔이 닿는 곳에서 PX4 로 호버 / hold / 이동시키고,
일부는 닿지 않는 곳에 두어 정책이 어떻게 반응하는지 본다 (2026-12-28).

```bash
ros2 launch ocean_sim2sim_bringup wamv_arm.launch.py                       # 학습 상자 A 에서 뽑음, yaw ±90°, 흔들림 호버 (기본 hover)
ros2 launch ocean_sim2sim_bringup wamv_arm.launch.py drone_motion:=static drone_groups:=A,B,C,D   # 리셋마다 A → B → C → D 차례
ros2 launch ocean_sim2sim_bringup wamv_arm.launch.py drone_motion:=static drone_point:=x55_y+00_z105 drone_yaw:=0   # 한 점, yaw 고정
ros2 launch ocean_sim2sim_bringup wamv_arm.launch.py drone_motion:=follow drone_groups:=A,B          # 태그 추종 hold (yaw 0)
ros2 run ocean_sim2sim_interface check_drone_positions [--reach-map <drone_grasp_rl>/outputs/reach_map/rb10_v1/maps.npz]
```

C / D 는 정지 호버만 허용하므로 `drone_motion:=static` 이 필요하다 (launch 기본은 `hover`: 그대로면 C / D 는 건너뛰거나 거절).
실행 중에 바꾸기: `ros2 param set /ocean_sim2sim_scene drone_point x95_y+00_z75` (다음 `/sim/reset` 부터).

## 1. 위치의 뜻 (drone_grasp_rl v2 와 같음)

- **잡는 점** 기준: 드론 몸체 원점이 아니라 그리퍼가 잡는 점. SPRY+ 는 허리 직선 구간 가운데 아래, 몸체 기준 (−4, 0, −8.3) mm
  (v2 `SPRY_GRASP_OFFSET`: 패드가 닫힐 때 TCP 보다 7.8 mm 위로 올라가므로 그만큼 아래). launch 드론 프리셋 `grasp_offset`,
  Iris 는 0 (몸체 원점, UR5 / v1 과 같음)
- **팔 base (`link0`) 수평 좌표**, 리셋하는 순간: 5 s 평균한 base 위치와 yaw (roll / pitch 뺌). 도달 범위·학습 상자·필터 상자가 모두
  이 좌표라 Isaac 기준 그대로 나눌 수 있다. 보트가 떠밀려도 매번 팔 기준으로 같은 조건
- 리셋 뒤 정지 / 흔들림 호버는 world 고정이라, **바람이 불면 보트가 떠밀려 팔 기준 위치가 바뀐다** (옆바람 5 m/s 에서 10.8 cm/s).
  정지 호버로 반응을 볼 때는 바람 없이 (파도는 괜찮음: Isaac 의 base 흔들림). hold / sweep 은 보트를 따라가므로 바람이 있어도 됨

## 2. 위치 묶음 (`ocean_sim2sim_interface/config/rb10_drone_positions.yaml`)

| 묶음 | 조건 (`rule`) | 점 | 드론 움직임 | 보는 것 |
|---|---|---|---|---|
| **A** 학습 상자 | v2 `GRASP_REGION` x 0.45–0.65, y ±0.20, z 0.70–0.80 안에서 균등 (`train`) | 상자 | 전부 (정지, 흔들림, rc, hold, sweep_y, sweep_x) | 주 평가: Isaac 과 같은 조건 |
| **B** 상자 밖, 닿고 보임 | 필터 상자 안, 도달 영역 안, 시작에 마커가 모든 yaw 에서 보임 (`reach_visible`) | 14 (상자에서 5 / 10–11 / 15–22 cm: 위, 위·앞, 좌우, 안쪽) | 정지, hold | 거리에 따른 일반화 |
| **C** 보이지만 못 잡음 | 필터 상자 밖, 시작에 보임 (`filter_out_visible`) | 6 (필터 상자 윗면 z 1.00 바로 위 z 1.05–1.08) | 정지만 | 필터에 막힐 때: 상자 면에서 멈추나, 허공에서 닫나 |
| **D** 시작에 안 보임 | 시작에 어떤 yaw 에서도 안 보임 (`not_visible`) | 9 (그리퍼 뒤 2, 옆 2, 앞 1, 필터 밖 3, 팔 너머 1) | 정지만 | 측정이 없을 때: 가만히, 찾기, 엉뚱한 움직임 |

- 점 이름 = cm, 예 `x55_y+00_z105` = (0.55, 0.00, 1.05)
- 허용하지 않는 움직임이면 (예 C 를 `drone_motion:=follow`) 그 묶음은 건너뛰고, `drone_point` 로 고른 점이면 리셋을 거절한다 (아무것도 안 바뀜)
- 참값 입력 정책 (TrueObs) 이면 "보임" 은 상관없다: D 는 도달 여부에 따라 B 또는 C 로 보면 된다 (응답의 `reach`, `in_filter_box`)
- **C 에는 팔이 못 닿는 점이 없다**: 필터 상자 위로 더 멀어지면 마커가 640×480 영상에서 20 px 보다 작아져 Gazebo 검출이 안 된다
  (z 1.10 에서 19.8 px). 팔이 못 닿는 점 (`x110_y+00_z75`) 은 D 에 있다

### 기준

| | 값 | 출처 |
|---|---|---|
| 학습 상자 | x 0.45–0.65, y ±0.20, z 0.70–0.80 | drone_grasp_rl `tasks/grasp_v2/env_cfg.py` `GRASP_REGION` |
| 필터 상자 (안전 필터가 TCP 목표를 자르는 상자) | x 0.30–0.90, y ±0.45, z 0.40–1.00 | drone_grasp_rl `tasks/grasp_v2/mdp/actions.py` `workspace_lower` / `_upper` |
| 도달 영역 | 그리퍼 위 향함 IK + 관절 여유 10° + 조작성 ≥ 최대의 25 % + 거리·높이 | drone_grasp_rl `scripts/reach_map.py`, `outputs/reach_map/rb10_v1` |
| 보임 1: 시야 | 마커 검은 사각형 전체가 D456 640×480 안 (2 px 여유), 깊이 0.08–1.5 m, 70° 이내 | drone_grasp_rl `mdp/sensors.py` `drone_estimate` (기본 시야) |
| 보임 2: 그리퍼 가림 | 검은 사각형 + 여백 절반 위 3×3 점 중 하나라도 그리퍼 뒤면 안 보임 | drone_grasp_rl `realistic` 시야의 손가락 검사. 가림 영역은 URDF visual 메시를 시작 자세 (그리퍼 열림) 의 카메라로 그려서 만든다 (`occluder_mask`) |
| 보임 3: 크기 | 마커 가장 짧은 변 ≥ 20 px | Gazebo 검출 한계 (이 저장소): 정면 17 px 은 잡히고, 35° 로 본 18.8 px 하나는 놓침 |

도달 영역 지도는 이 저장소에 없다 (Isaac 결과물). 점마다 지도 값을 `reach` 로 파일에 적어 두고, `check_drone_positions --reach-map`
이 지도와 같은지 확인한다. A 상자는 지도에서 100 % 도달.

**시작 자세에서 보이는 곳**: 카메라는 위를 보고 (TCP (0.55, 0, 0.60)), 그리퍼가 영상 아래 약 40 % (화소 18.7 %) 를 가린다 = TCP 보다
앞쪽. 그래서 보이는 영역은 위로 넓어지는 원뿔에서 앞쪽을 뺀 모양이다: 상자 높이 z 0.74 에서 x 0.42–0.66 (앞쪽은 그리퍼), y ±0.16.
**학습 상자도 시작에 보이는 것은 67 % (200 개 뽑기 중 133)** 다 (시야만 보면 87 %, 낮은 옆 모서리와 앞쪽 모서리가 빠짐).
Isaac v2 teacher 는 기본 시야 (가림 없음) 로 학습했으므로, 마커 입력 정책을 Gazebo 에서 돌리면 A 에서도 시작부터 마커가 안 보이는
경우가 약 1/3 생긴다.

## 3. yaw

드론 yaw = base 방향 + 오프셋. `drone_yaw_deg` (RB10 기본 [−90, 90]: 리셋마다 균등, drone_grasp_rl `-Yaw` 과제와 같음.
허리 잡기는 180° 대칭이라 이 범위면 모든 방향). 숫자 하나면 고정 (`drone_yaw:=0`), 두 개면 그 범위에서 균등.

**태그 추종 (`drone_motion:=follow`) 은 `drone_yaw_deg_follow` (기본 0)**: 드론 카메라가 앞쪽 아래의 태그를 봐야 해서.
`-Yaw` 이전 과제로 학습한 정책은 `drone_yaw:=0` 으로 돌린다.

## 4. 리셋 응답에 더해진 것

| 키 | 뜻 |
|---|---|
| `drone_group`, `drone_target` | 묶음, 점 이름 (상자면 `A_box`) |
| `drone_grasp_base` | 잡는 점 (팔 base 수평 좌표) |
| `drone_pos_base` | 드론 몸체 원점 (= 잡는 점 − Rz(yaw) `grasp_offset`) |
| `drone_yaw_offset_deg` | base 방향에서 돌린 yaw |
| `drone_labels` | `train_box_dist` (학습 상자에서 거리), `in_filter_box`, `reach` (지도 값), `visible` (시작 자세에서 마커가 보이나), `marker_depth`, `marker_angle_deg` |
| `drone_motion` | 그 리셋의 드론 움직임 (`static`, `follow_hold`, ...) |

모든 뽑기 (묶음 차례, 상자 안 위치, 점 순서, yaw) 는 `seed` 와 리셋 번호에서 나온다: 같은 seed = 같은 순서.

## 5. 확인

### `check_drone_positions` (오프라인, 7 s)

점마다 yaw 7 개 (−90 … 90°) 로: 학습 상자 거리, 필터 안팎, 도달 (지도), 보임 (시야 + 그리퍼 가림 + 크기), 마커 크기,
**팔·그리퍼·카메라·보트와 드론 (몸체 메시 + 프로펠러 원판) 사이 최소 거리** (시작 자세, 1 cm 간격 표면 점). 묶음 규칙 + 여유 ≥ 5 cm.

결과 (2026-12-28, `--reach-map rb10_v1`): **PASS**. 지도 값 29 / 29 일치.

| | 보임 | 마커 (가장 짧은 변) | 최소 여유 |
|---|---|---|---|
| A (200 개 뽑기) | 133 / 200 (67 %) | | 5.8 cm (손가락) |
| B | 14 / 14 모든 yaw | 23–36 px | 11.4 cm (`x40_y+00_z90`, link2) |
| C | 6 / 6 모든 yaw | 20–22 px | 25.2 cm |
| D | 0 / 9 어떤 yaw 에서도 (그리퍼 뒤 2) | | 14.5 cm |

뺀 것: base 가까운 띠 (x 0.35–0.40, z 0.75, 조작성이 낮아 도달 영역 밖) 는 팔뚝과 1–3 cm. 상자 앞쪽 위 (x 0.70–0.80) 는 그리퍼에 가려 B 대신
D 로 (2 개). 필터 상자 위로 10 cm 이상은 마커가 20 px 미만.

### Gazebo (고정 드론, 잔잔한 물, 2026-12-28)

`drone_point` 로 29 점 + A 10 번 뽑기를 차례로 리셋하고, 리셋 1.5 s 뒤:

| 항목 | 결과 |
|---|---|
| 드론 위치 (`/drone/odometry`) vs 응답의 world 위치 | 0.2 mm (39 / 39) |
| yaw (base 방향 + 오프셋) | 0.00° |
| 몸체 = 잡는 점 − Rz(yaw) `grasp_offset` | 0.008 mm 이하 |
| 드론 접촉 (`/drone/contacts`), protective stop | 0, 없음 |
| **`visible` 표시 vs 손목 영상 ArUco 검출 (OpenCV, DICT_4X4_50 id 0)** | **39 / 39 일치** |
| 없는 점 이름 | 거절, 아무것도 안 바뀜 |

처음 (그리퍼 가림 없이) 은 35 개 중 9 개가 "보임" 인데 검출 안 됨: 모두 마커가 영상 아래 그리퍼 뒤 (8) 또는 경계 크기 (1).
URDF 로 그린 그리퍼 영역과 Gazebo 영상의 회색 영역은 IoU 0.989.

### PX4 (SPRY+, 잔잔한 물, 2026-12-28)

리셋 뒤 10 s (`/drone/px4/state`: 실제 위치 − 목표):

| 점 | 묶음 | 움직임 | yaw 오프셋 | 호버 RMS | yaw 오차 최대 |
|---|---|---|---|---|---|
| `x55_y+00_z108` | C | static | 70.4° | 9.2 mm | 0.08° |
| `x55_y+30_z105` | C | static | −56.5° | 9.3 mm | 0.09° |
| `x110_y+00_z75` | D | static | −73.2° | 9.0 mm | 0.08° |
| `x55_y-60_z75` | D | static | 74.5° | 8.8 mm | 0.08° |
| `x70_y+00_z80` | D | static | −42.5° | 9.1 mm | 0.08° |
| A 뽑기 | A | static | −62.0° | 9.2 mm | 0.07° |
| `x65_y+00_z90` | B | follow hold (15 s) | 0 (`drone_yaw_deg_follow`) | 12.9 mm | 0.14° |
| `x55_y-20_z85` | B | follow hold | 0 | 12.5 mm | 0.12° |
| A 뽑기 | A | follow hold | 0 | 12.9 mm | 0.12° |

- 공중 시작은 어느 점에서나 같음: 앵커를 놓기까지 1.0 s, 놓을 때 추력 7.8–8.1 N
- 허용하지 않는 움직임: launch 기본 `drone_motion:=hover` 에서 C / D 점은 거절됨, `follow` 에서 C 점도 거절됨 (아무것도 안 바뀜)

**추종 hold + 드론 카메라 (B 14 점 + A 4 번, 리셋 뒤 12 s)**: 드론 카메라 (`tag_follow.yaml` `camera`, 추종 모드에서만 붙음, yaw 0 으로
앞쪽 태그를 봄) 는 18 / 18 에서 태그를 모든 프레임 검출 (태그 78–141 px), 추종 RMS 10.5–11.5 mm, 접촉 0.
손목 영상 ArUco 검출 (0.25 s 마다): 15 점 100 %, `x65_y+00_z90` 94 %, `x70_y+00_z95` 96 % (마커가 그리퍼 경계 바로 위라 호버
흔들림에 가끔 가림), `x55_y+30_z100` 96 % (23 px). 드론 카메라 몸체 (visual) 는 마커를 가리지 않았다. Isaac 드론에는 이 몸체가 없다.

**바람이 있을 때 (5 m/s, +y 로, 정지 호버, 같은 점 `x55_y+00_z105` / `x55_y+00_z85`)**: yaw 에 따라 PX4 위치 유지가 다르다.

| yaw 오프셋 | 접근 끝 오차 (30 s) | 호버 RMS (8 s) | 오차 방향 |
|---|---|---|---|
| 0° (바람이 기체 옆 = y 축) | 8.0–8.6 cm | 91–92 mm | 바람 쪽 |
| 90° (바람이 기체 앞뒤 = x 축) | 28–29 cm | 334–337 mm | 바람 쪽 |

PX4 추정 위치는 실제와 3 mm 이내로 맞다. 그러니 PX4 가 바람 힘을 다 못 받아내 목표에서 바람 쪽으로 밀려 있는 것이다.
비행 파일의 기체축 선형 항력 (`linear_drag` [0.5, 0.3, 0], Iris 값 추정) 이 x 축으로 더 크다.
바람이 있으면 정지 호버는 어차피 보트가 떠밀려 팔에 대해 움직인다 (10.8 cm/s). 그래서 이 위치 평가는 잔잔한 물을 기준으로 한다.
추종 (yaw 0) 은 영향이 적다. PX4 쪽 원인 (속도 적분이 왜 오차를 못 없애는지) 은 따로 볼 일이다.
