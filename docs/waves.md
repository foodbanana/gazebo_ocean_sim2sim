# 파도 세기별 평가 조건

작성: 2026-11-03

## 1. 파도 설정

VRX 파도는 world 의 `vrx::PublisherPlugin` 이 2 s 마다 `/vrx/wavefield/parameters` 로 보내는 값으로 정해진다
(보트 부력 `vrx::Surface` 와 파도 모양 `coast_waves` 가 같은 값을 읽음).

| world | gain | period [s] | direction | steepness |
|---|---|---|---|---|
| `empty_ocean` | 0.3 | 5 | 0 | 0 |
| `empty_ocean_calm` | 0 | 5 | 0 | 0 |

launch 인자로 바꿀 수 있다 (world 파일 복사본을 임시 폴더에 만들어 씀, 끝나면 지움):

```bash
ros2 launch ocean_sim2sim_bringup wamv_arm.launch.py wave_gain:=0.18          # wave_period:=5
```

바람: 기본 0 m/s (Isaac Sim 과 같음). launch 인자로 켤 수 있다 (6 장).

## 2. 세기별 로봇 베이스 움직임 (측정, 2026-11-03)

`/base/odom` (로봇 마운트) 과 `/base/imu` (당시 VRX IMU 위치 (0.3, −0.2, 1.3), 지금은 (−0.15, 0, 1.3)) 를 60 s 기록. drone_mode fixed (보트 움직임만 봄).

| gain | 상하 표준편차 | 상하 최대-최소 | 주기 | 앞뒤 최대-최소 | 좌우 | roll 최대-최소 | pitch 최대-최소 | 가속도 (중력 뺀) RMS | 자이로 RMS |
|---|---|---|---|---|---|---|---|---|---|
| 0 | 0 mm | 0 mm | - | 0 | 0 | 0° | 0° | 0.021 m/s² | 0.95 °/s |
| 0.1 | 14.8 mm | 74 mm | 4.9 s | 18 mm | 4 mm | 0.18° | 0.71° | 0.032 | 0.94 |
| 0.3 (empty_ocean) | 43.8 mm | 223 mm | 4.9 s | 110 mm | 19 mm | 0.55° | 2.14° | 0.076 | 1.12 |
| 0.5 | 73.0 mm | 372 mm | 4.9 s | 285 mm | 40 mm | 0.92° | 3.57° | 0.121 | 1.36 |
| 0.8 | 117.6 mm | 597 mm | 4.9 s | 686 mm | 85 mm | 1.48° | 5.72° | 0.193 | 1.81 |

- 상하 움직임은 gain 에 비례: **표준편차 ≈ 147 mm × gain**. 주기는 파도 주기 (5 s) 그대로
- 보트가 파도 방향 (x) 으로 앞뒤로 크게 움직이고 **조금씩 떠밀려 감** (앞뒤 최대-최소에 떠밀림이 포함). 드론은 world 에 떠 있으므로
  에피소드 동안 드론과 로봇 사이 거리가 바뀜 (30 s 에피소드 기준 gain 0.3 에서 수 cm)
- 각도 (roll·pitch) 는 작다: gain 0.8 에서도 pitch 최대-최소 5.7°
- 자이로 RMS 0.95 °/s 는 IMU 잡음 (VRX 설정, 정지 상태에서도)

## 3. Isaac Sim Stewart 프리셋과 비교

Isaac Sim 움직이는 베이스 (Stewart, `docs/moving_base.md`) 는 6 축 사인파: big 진폭 x 0.15, y 0.10, z 0.15 m, roll·pitch 6°, yaw 3°,
mid = big × 0.5, small = big × 0.25 (수집 주력 small, 일부 mid). 사인파 진폭 A 의 표준편차 = A / √2.

| Isaac 프리셋 | z 진폭 (표준편차) | roll·pitch 진폭 | 같은 상하 표준편차가 되는 Gazebo gain | 그 gain 의 pitch 최대-최소 (Isaac 최대-최소) |
|---|---|---|---|---|
| small | 37.5 mm (26.5 mm) | 1.5° | **0.18** | 약 1.3° (3°) |
| mid | 75 mm (53 mm) | 3° | **0.36** | 약 2.6° (6°) |
| big | 150 mm (106 mm) | 6° | **0.72** | 약 5.1° (12°) |

- 상하 움직임을 기준으로 맞추면 보트의 기울기는 Stewart 보다 작다 (절반 정도). 앞뒤는 보트가 더 크다 (떠밀림 포함)
- 움직임 모양이 다르다: Stewart 는 축마다 정해진 사인파, 보트는 파도 스펙트럼 + 떠밀림
- Isaac 의 잡기 가능 시간 비율 (기구학만): small 94 %, mid 26 %, big 4.5 % (big 은 시작 자세 충돌 위험으로 수집 안 함)

## 4. 평가 조건

**정하지 않음 (2026-11-03 사용자 결정)**: 실제 배의 IMU 데이터를 보고, Gazebo 파도 (gain·period·direction) 와 Isaac Sim Stewart 움직임을
그 데이터에 맞춰 나중에 정한다. 그 전까지는 `world:=empty_ocean_calm` (파도 없음) 과 필요한 gain 을 `wave_gain:=` 으로 직접 준다.
3 장의 "같은 상하 표준편차가 되는 gain" 은 참고 값.

## 5. 정해야 할 것

- **보트 떠밀림 → 그대로 둠 (2026-11-03 사용자 결정 (a))**: 보트는 파도에 떠밀리고, world 에 떠 있는 드론과의 거리가 에피소드 중 바뀐다.
  이것이 보려는 현상이고, 이를 다루는 알고리즘 (떠밀림·흔들림 보상) 을 따로 만들 예정. 추진기 자리 유지·리셋 때 제자리 옮기기는 하지 않음

## 6. 바람 (2026-12-23)

VRX `vrx::USVWind` (world 파일) 가 보트에 바람 힘을 준다. launch 인자로 바꾼다 (파도처럼 world 파일 임시 복사본):

```bash
ros2 launch ocean_sim2sim_bringup wamv_arm.launch.py wind_speed:=5 wind_direction:=1.5708
```

| 인자 | world 요소 | 뜻 |
|---|---|---|
| `wind_speed` | `wind_mean_velocity` | 평균 풍속 [m/s], 0 이상 |
| `wind_direction` | `wind_direction` [deg] | 바람이 **불어 가는** 방향 [rad], world +x 에서 (0 = 처음 뱃머리 쪽, `wave_direction` 과 같은 규칙). launch 가 deg 로 바꿔 넣음. world 기본값 240° |
| `wind_gust` | `var_wind_gain_constants` | 돌풍 표준편차 [m/s] (Ornstein–Uhlenbeck, 시간 상수 2 s, `random_seed` 10 고정 → 매번 같은 돌풍), 0 이상 |

- 힘: world 축마다 c · w|w|, c = (0.5, 0.5, 0.33) (`wamv/base_link`). 보트 방향과 관계없이 world 기준이다
- 회전 토크: −2 · c_z · w_x · w_y. 이것도 보트 방향과 관계없다. 그래서 비스듬한 바람 (축이 아닌 방향, 예 240°) 은 보트를 **계속 돌린다** (바람을 향해 서는 복원이 없음).
  축 방향 바람 (0°, 90°, ...) 은 토크 0
- 풍속 토픽 `/vrx/debug/wind/speed` (평균 + 돌풍), `/vrx/debug/wind/direction` [deg]. world 의 `update_rate` 를 10 → 50 Hz 로 올렸다 (드론이 이 값을 읽으므로. 벽시계 기준)
- **드론에도 같은 바람이 분다** (`drone_wind:=false` 면 보트에만): PX4 bridge 가 위 토픽을 읽어 드론 공기저항에 v − w 를 쓴다 ([`drone_px4.md`](drone_px4.md) 9 장). Isaac Sim 드론에는 바람이 없다
- 바람이 있으면 PX4 `MPC_THR_HOVER` 를 기체 값으로 바꾼다 (launch 가 자동, [`drone_px4.md`](drone_px4.md) 9 장)
- `record_run.py` 도 `--wind-speed`, `--wind-direction-deg`, `--wind-gust` 를 받고, meta.json `wind` 에 실제 값을 적는다

### 보트 떠밀림 측정 (2026-12-23, 드론 없음, 60 s, `follow_eval.py run A_* --drone-mode none`)

떠밀림 = 로봇 base 수평 위치의 직선 맞춤 기울기 (60 s), 회전 = yaw 의 직선 맞춤 기울기.

| 조건 | 떠밀림 [cm/s] | 방향 [deg] | 회전 [deg/s] | 예상 |
|---|---|---|---|---|
| 바람 2 m/s → 0° | 1.91 | 0 | 0 | 2 cm/s |
| 바람 3 m/s → 0° | 4.12 | 0 | 0 | 4 cm/s |
| 바람 5 m/s → 0° | 10.37 | 0 | 0 | 11 cm/s |
| 바람 10 m/s → 0° | 31.75 | 0 | 0 | 33 cm/s |
| 바람 5 m/s → 240° | 8.77 | −109 | **−0.49** (60 s 에 −30°) | 회전 약 0.5°/s |
| 바람 10 m/s → 240° | 28.4 | −110 | **−1.88** (60 s 에 −113°) | 회전 약 2°/s |
| 파도 gain 0.3 → 0° (바람 없음) | 0.19 | **−174** (파도 반대) | 0 | |
| 파도 gain 0.3 → 90° | 0.18 | **−86** (파도 반대) | 0 | |
| 파도 gain 0.6 → 0° | 0.73 | **−174** | 0 | |
| 파도 0.3 → 0° + 바람 5 m/s → 0° | 10.24 | 0 | 0 | |
| 파도 0.3 → 0° + 바람 5 m/s → 180° | 10.50 | 180 | 0 | |

- 바람 떠밀림은 예상 (선형 xU 100 + 제곱 xUU 150 저항과 바람 힘 0.5 · w² 의 균형) 과 맞다. 파도가 같이 있어도 거의 같다 (바람이 지배)
- 비스듬한 바람 (240°): 예상한 대로 보트가 계속 돈다 (USVWind 토크가 보트 방향과 무관). 떠밀림 방향이 240° (= −120°) 가 아닌 것은
  보트가 돌면서 몸체 기준 저항 (x 와 y 가 다름) 이 바뀌기 때문
- **파도만 있을 때 파도 반대쪽으로 떠밀림**: 크기는 gain 제곱에 비례 (0.3 → 0.19, 0.6 → 0.73 cm/s), 바람 떠밀림보다 훨씬 작다.
  VRX 모델 때문으로 보인다. `vrx::Surface` 부력은 world 수직 방향 힘만 준다. `SimpleHydrodynamics` 저항은 잔잔한 물 기준의 **몸체 좌표** 속도에 건다
  (파도 입자 속도 없음, 2 차 파랑 표류력 모델 없음). 그래서 상하 운동에 대한 큰 저항 (zW 500) 이 pitch 로 기운 몸체 z 축을 따라 작용한다.
  상하 속도와 pitch 가 같이 움직이므로 평균하면 수평 힘이 남는다. 그 부호가 위상에 따라 정해진다. 실제 바다의 파랑 표류력은 파도가 가는 쪽으로 민다 (부호가 반대)
