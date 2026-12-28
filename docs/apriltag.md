# 보트 갑판의 AprilTag

작성: 2026-12-22 · 패키지 `ocean_sim2sim_description`

드론이 카메라로 보트를 따라가도록 (`drone_motion:=follow`, [`tag_follow.md`](tag_follow.md)) 보트에 AprilTag 판을 붙여 두었다.

**2026-12-23 위치 바꿈**: 처음 (2026-12-22) 에는 로봇 base 뒤 갑판 위 (−0.45, 0, 1.30) 에 평평하게 붙였다.
드론 카메라로 시험해 보니 그 자리는 쓸 수 없었다 (자세한 내용은 [`tag_follow.md`](tag_follow.md) 3 장):
- 드론에서 뒤쪽을 보면 시선 사이에 팔이 있다. 드론 위치 9 곳 가운데 6 곳에서 검출률 0 %
- 앞쪽 갑판 끝 (0.78, 0) 에 평평하게 두면 시작 자세의 그리퍼가 태그를 가린다. 바람 속 추종에서 검출률 46 %

그래서 **갑판 앞 끝에 0.40 m 받침대를 세우고 그 위에** 판을 얹었다. 드론 카메라는 앞쪽 아래를 본다.

## 1. 붙인 것

| 항목 | 값 |
|---|---|
| 종류 | AprilTag `tag36h11`, ID 0 |
| 크기 | 검은 사각형 한 변 0.20 m (검출기의 tag size). 흰 여백 1 칸 포함 판 0.25 m × 0.25 m |
| 두께 | 3 mm |
| 위치 | `wamv/base_link` (0.90, 0, 1.70) = 갑판 앞 끝 (갑판 `top_base` x ≤ 0.925) 의 받침대 위, 갑판 윗면보다 0.40 m 높음. 로봇 base 기준 (0.90, 0, 0.40): 드론 자리 (x 0.45 ~ 0.65, z 0.70 ~ 0.80) 의 앞쪽 아래 |
| 받침대 | 0.03 m × 0.03 m × 0.40 m 흰 사각 기둥, 판 링크의 일부 (겉모습, 충돌은 판과 같이 `apriltag_collision`, 질량 없음). `apriltag_stand:=0` = 받침대 없이 갑판 위에 놓음 (`apriltag_xyz` z 를 1.30 으로) |
| 방향 | 위를 향함. 이미지 위쪽 = 보트 앞 (+x) |
| 충돌 | **끔** (2026-12-28 사용자 결정): Isaac 학습 장면에는 태그가 없어 정책이 피하는 법을 모른다. 드론이 앞쪽 아래에 있을 때 손목이 판에 부딪혀 보호 정지 ([`rl_policy.md`](rl_policy.md) 10 장). `apriltag_collision:=true` = 켬 (실제로 붙인 판처럼 드론·팔이 닿음) |
| 질량 | 모름 → 1e-5 kg (URDF 링크에 질량이 있어야 해서 넣은 값. 보트 링크에 합쳐지고 영향 없음) |
| TF | `apriltag` (판 바닥 중심), `apriltag_frame` (윗면 중심, z 위, x = 이미지 위쪽) |

![뱃머리 받침대 위의 태그](apriltag_post.jpg)

(2026-12-23 지금 자리에서 찍음. 시험용 카메라를 보트 옆 앞쪽에 잠깐 띄움. 오른쪽 아래가 보트 앞, 드론은 PX4 hover 중, 빨간 상자가 IMU)

## 2. 파일

| 파일 | 내용 |
|---|---|
| `urdf/apriltag.xacro` | 매크로 `apriltag_plate`: 판 메시 (겉모습), 상자 (충돌, `collision` 인자로 켤 때만), 고정 관절 |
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
| `apriltag_xyz` | `0.90 0 1.70` | 판 바닥 중심, `wamv/base_link` 기준 [m] (갑판 윗면 z = 1.30) |
| `apriltag_stand` | `0.40` | 판 아래 받침대 높이 [m] (0 = 없음) |
| `apriltag_yaw` | `0` | z 축 회전 [rad] |
| `apriltag_mass` | `1e-5` | 판 질량 [kg] (실제 무게를 알면 넣는다) |
| `apriltag_collision` | `false` | 판과 받침대의 충돌 (`true` = 켬). 겉모습은 항상 있어서 드론 카메라 추종에는 영향 없음 |

```bash
ros2 launch ocean_sim2sim_bringup wamv_arm.launch.py xacro_args:="apriltag_stand:=0 apriltag_xyz:='-0.45 0 1.30'"   # 처음 위치"
```

## 4. 확인 (2026-12-22 처음 위치, headless, 잔잔한 물)

| 항목 | 결과 |
|---|---|
| URDF → SDF | 판의 겉모습 (충돌을 켜면 충돌도) 이 `wamv/base_link` 에 합쳐짐 (`..._lump__apriltag_visual`, `_collision`) |
| TF | `apriltag_frame` world (−0.438, −0.001, 1.195) (보트가 떠 있어 갑판 높이가 1.30 보다 낮음) |
| 검출 | 위 1.2 m 의 시험 카메라 (640 × 480, 가로 60°): ID 0, 비트 오류 0, decision margin 120 |
| 크기 | tag size 0.20 m 로 계산한 거리 1.206 m (실제 1.200 m, 0.5 %) |
| 손목 카메라 | 시작 자세에서 태그 안 보임 (검출 없음) → 정책 입력 영상에 들어가지 않음 |
| 회귀 시험 | `regression.py --quick` 15/15 PASS (그리퍼, 보호 정지, 리셋, 잡기 데모; RTF 1.00) |

새 위치 (받침대 위, 2026-12-23): 드론 카메라에서 0.35 ~ 0.6 m, 100 ~ 200 px 크기로 보인다. 시작 자세의 손목 카메라에는 보이지 않는다
(손목 카메라는 위쪽 드론을 봄; 드론 위치 11 곳에서 확인). 검출 결과는 [`tag_follow.md`](tag_follow.md) 참고.

## 5. 추종

추종은 [`tag_follow.md`](tag_follow.md) 에 정리했다 (`ocean_sim2sim_follow` 패키지, `drone_motion:=follow`).
Isaac Sim (drone_grasp_rl `assets/apriltag.py`) 에는 예전 자리 (로봇 base (−0.45, 0, 0), 바닥에 눕힘) 의 판이 있다 (2026-12-23 기준).
새 자리 (뱃머리 받침대) 로 옮길지는 Isaac 쪽에서 정한다. 받침대 위 태그는 손목 카메라에 보이지 않으므로 정책 입력과는 관계없다.
