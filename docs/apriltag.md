# 보트 갑판의 AprilTag

작성: 2026-12-22 · 패키지 `ocean_sim2sim_description`

나중에 드론이 카메라로 보트를 따라가는 방식도 쓸 수 있게, 갑판에 AprilTag 판을 붙여 두었다.
**지금은 태그 판만 있다.** 드론 카메라, 검출기 (`apriltag_ros`), 따라가기 노드는 추종을 하기로 정하면 그때 넣는다 (2026-12-22 사용자 결정).

## 1. 붙인 것

| 항목 | 값 |
|---|---|
| 종류 | AprilTag `tag36h11`, ID 0 |
| 크기 | 검은 사각형 한 변 0.20 m (검출기의 tag size). 흰 여백 1 칸 포함 판 0.25 m × 0.25 m |
| 두께 | 3 mm |
| 위치 | `wamv/base_link` (−0.45, 0, 1.30) = 갑판 위, 로봇 base (0, 0) 와 IMU (−0.15, 0) 뒤. 판이 차지하는 곳 x −0.575 ~ −0.325, y ±0.125 |
| 방향 | 위를 향함. 이미지 위쪽 = 보트 앞 (+x) |
| 충돌 | 켬 (실제로 붙인 판: 드론이 떨어지면 닿고, 팔이 닿으면 다른 갑판 물체처럼 접촉으로 잡힘) |
| 질량 | 모름 → 1e-5 kg (URDF 링크에 질량이 있어야 해서 넣은 값. 보트 링크에 합쳐지고 영향 없음) |
| TF | `apriltag` (판 바닥 중심), `apriltag_frame` (윗면 중심, z 위, x = 이미지 위쪽) |

![위에서 본 태그](apriltag_top.png)

(시험용 카메라를 태그 윗면 1.2 m 위에 잠깐 띄워 찍음. 화면 위 = 보트 앞: 위쪽이 UR5, 빨간 상자가 IMU)

## 2. 파일

| 파일 | 내용 |
|---|---|
| `urdf/apriltag.xacro` | 매크로 `apriltag_plate`: 판 메시 (겉모습), 상자 (충돌), 고정 관절 |
| `urdf/wamv_with_arm.urdf.xacro` | 붙이기 + xacro 인자 (아래) |
| `meshes/apriltag/tag36h11_00000.{png,obj,mtl}` | 태그 이미지 (640 px, 10 × 10 칸) 와 단위 상자 메시 (윗면에만 이미지, 나머지 흰색) |
| `scripts/make_apriltag.py` | 다른 ID 만들기: `python3 scripts/make_apriltag.py --id 3` → `tag36h11_00003.*` |

이미지는 OpenCV `DICT_APRILTAG_36h11` 로 만든다 (만든 뒤 OpenCV 로 다시 읽어 ID 확인).
AprilTag 3 라이브러리 (`pupil-apriltags`, `apriltag_ros` 가 쓰는 것과 같은 라이브러리) 로도 ID 0, 비트 오류 0 으로 읽힌다.

## 3. 바꾸기 (launch 의 `xacro_args`)

| xacro 인자 | 기본값 | 뜻 |
|---|---|---|
| `apriltag` | `true` | `false` = 태그 판 없음 |
| `apriltag_file` | `tag36h11_00000` | `meshes/apriltag/` 의 파일 이름 (다른 ID 는 `make_apriltag.py` 로 먼저 만든다) |
| `apriltag_size` | `0.20` | 검은 사각형 한 변 [m] (판 = × 10 / 8) |
| `apriltag_thickness` | `0.003` | 판 두께 [m] |
| `apriltag_xyz` | `-0.45 0 1.30` | 판 바닥 중심, `wamv/base_link` 기준 [m] (갑판 윗면 z = 1.30) |
| `apriltag_yaw` | `0` | z 축 회전 [rad] |
| `apriltag_mass` | `1e-5` | 판 질량 [kg] (실제 무게를 알면 넣는다) |

```bash
ros2 launch ocean_sim2sim_bringup wamv_arm.launch.py xacro_args:="apriltag_size:=0.15 apriltag_xyz:='-0.5 0 1.30'"
```

## 4. 확인 (2026-12-22, headless, 잔잔한 물)

| 항목 | 결과 |
|---|---|
| URDF → SDF | 판의 충돌·겉모습이 `wamv/base_link` 에 합쳐짐 (`..._lump__apriltag_collision`, `_visual`) |
| TF | `apriltag_frame` world (−0.438, −0.001, 1.195) (보트가 떠 있어 갑판 높이가 1.30 보다 낮음) |
| 검출 | 위 1.2 m 의 시험 카메라 (640 × 480, 가로 60°): ID 0, 비트 오류 0, decision margin 120 |
| 크기 | tag size 0.20 m 로 계산한 거리 1.206 m (실제 1.200 m, 0.5 %) |
| 손목 카메라 | 시작 자세에서 태그 안 보임 (검출 없음) → 정책 입력 영상에 들어가지 않음 |
| 회귀 시험 | `regression.py --quick` 15/15 PASS (그리퍼, 보호 정지, 리셋, 잡기 데모; RTF 1.00) |

## 5. 나중에 추종을 하게 되면 (지금은 하지 않음)

- 드론에 카메라 (실제로 쓸 카메라의 화각·해상도·각도), `apriltag_ros` (Jazzy 패키지 `ros-jazzy-apriltag-ros`), 따라가기 노드
- 따라가기는 지금 PX4 Offboard 위치 목표 경로 (`PX4Commander`) 를 그대로 쓰고, 목표만 "world 고정점" → "태그 위치 + 상대 오프셋" 으로 바뀐다
- 드론이 배에 대한 상대 위치로 움직이게 되므로, 보트 떠밀림을 드론이 따라가며 상쇄한다 (지금 일부러 남겨 둔 떠밀림 현상과 목적이 다름)
- Isaac Sim 에도 같은 태그를 붙일지는 그때 정한다 (지금 위치는 손목 카메라에 안 보여 정책 입력과는 무관)
