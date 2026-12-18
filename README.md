# 전동 스탠드 시뮬레이션 (소프트웨어 개발용)

LED와 카메라가 달린 4축 스탠드의 MuJoCo 시뮬레이션입니다. 실제로 출력한 파트의 모양과 무게가 들어 있습니다.
설계 배경은 `adaptive_lamp_mujoco_spec.md`, 모습은 `renders` 폴더의 그림을 보세요.
코딩 에이전트(Codex 등)는 `AGENTS.md`의 지침을 따릅니다.

## 설치
Python 3.10 이상.
```
python -m venv .venv
.venv\Scripts\activate            # macOS/Linux: source .venv/bin/activate
pip install -r requirements.txt
```

## 실행
```
python run_lamp.py --cad --demo     # 창 + 슬라이더, 자동 시연
python run_lamp.py --cad            # 창 + 슬라이더
python run_lamp.py --cad --check    # 화면 없이 모델 확인
python run_lamp.py --cad --motor    # 화면 없이 관절별 왕복 시험
python example_api.py               # 코드에서 쓰는 예제
python example_perception.py        # 가짜 인식(MediaPipe/YOLO 형식) 예제
```
- 창 조작: 왼쪽 드래그 회전, 오른쪽 드래그 이동, 휠 확대. 제어 창의 `카메라 전환`으로 헤드 카메라 화면을 볼 수 있습니다.
- **macOS**에서는 창 모드를 `mjpython run_lamp.py --cad`로 실행해야 합니다(MuJoCo 제약). 화면 없는 모드는 `python`으로 됩니다.
- `--cad`를 빼면 단순 상자 모델로 돕니다(빠르지만 무게와 모양이 대략적임).
- 창 모드는 `run_log.csv`에 관절, 토크, 광축을 기록합니다.

## 손과 카메라 화면
- **손:** 제어 창의 손 슬라이더(앞뒤, 좌우, 높이, 회전)로 움직이거나, 뷰어에서 손을 **더블클릭 → Ctrl + 오른쪽 드래그**합니다. 손은 빛을 가리고 그림자를 만들지만 스탠드와 부딪히지는 않습니다.
- **카메라 화면:** 제어 창 아래에 헤드 카메라 영상이 실시간으로 나옵니다. 큰 화면을 카메라 시점으로 바꾸려면 `카메라 전환`.
- 코드에서는 `lamp.set_hand(...)`, `lamp.camera_image()` (아래 표와 `example_api.py` 참고).
- **가짜 인식:** 하드웨어가 없는 동안 `fake_perception.py`가 손 21점(MediaPipe 형식)과 물체 사각형(YOLO 형식)을 정답에서 만들어 줍니다. 제어 창의 "인식 결과 표시"로 화면에서 볼 수 있습니다. 자세한 내용과 팀의 시작 과제는 `AGENTS.md`.

## main 제어기 연결 (`sl_bridge/`, `demo/`)
[Embedded_System](https://github.com/rkdtjr/Embedded_System) main 브랜치의 C 제어기(`shadowless_control.c`, 수정 없음)를 시뮬 램프에 연결합니다. 손 슬라이더로 손을 옮기면 제어기가 4축 각도를 계산하고, 관절 슬라이더에 제어기 출력이 표시됩니다.
```
cd sl_bridge && gcc -std=gnu99 -O2 -o sim_bridge sim_bridge.c shadowless_control.c -lm && cd ..   # Windows는 -o sim_bridge.exe
python demo/demo_follow_app.py --cad      # 손 슬라이더 + main 제어기
python demo/demo_app.py --cad             # 관절 슬라이더만 (데모 시점)
```
- 브리지 형식과 main 제어기 갱신 방법: `sl_bridge/README.md`
- 시작할 때 손을 헤드 카메라 아래 책상 위(작업점 약 (240, 0) mm)에 둡니다. 헤드 카메라 시야(수직 41°) 밖에서는 제어기가 손을 찾지 못합니다.

검증 결과 (2026-12-17~18, main `338b81b` 제어기, 고정·이동 손)

| 조건 | 조준 오차 | 램프–작업점 거리 (목표 320 mm) |
|---|---|---|
| 손 고정 2개 위치, 12 s | 0.4°, 0.7° | 324, 313 mm |
| 3~4 cm/s로 4개 지점 연속 이동 | ≤ 0.7°, 추적 손실 0회 | 286 ~ 323 mm |
| 손 슬라이더 경로 (Y +100, X +80, Y −220 mm, 회전 −60°) | 0.3 ~ 1.0° | 281 ~ 304 mm |

- 15 cm 순간 이동 시 손이 헤드 카메라 시야 밖으로 벗어나 추적 실패
- 손이 정면에 있어도 J1이 약 −50° 회전. 추정 원인: `sl_plan_base_pose`가 사선 조명 자세를 선택

## 관절

| 관절 | 서보 | 움직임 | 축 | 범위 | + 방향 |
|---|---|---|---|---|---|
| J1 | MG996R | 좌우 회전 | 수직 | ±90° | 위에서 볼 때 반시계 (+X → +Y) |
| J2 | MG996R | 팔 상하 | 수평 | -30 ~ +45° | 팔을 올림 |
| J3 | SG90 | 손목 롤 | 팔 방향 | ±60° | 빛이 +Y(왼쪽)로 기울어짐 |
| J4 | SG90 | 손목 피치 | 수평 | ±60° | 빛이 앞(+X)으로 기울어짐 |

- 모든 관절 0°: 팔 수평, LED와 카메라가 바로 아래를 봄. J4 = -J2로 두면 팔 높이와 상관없이 수직 아래를 유지합니다.
- 좌표: 미터, 라디안. 책상 면 z=0, 앞쪽 +X, 왼쪽 +Y, 위 +Z. J2 축 높이 0.28 m, J2~손목 0.23 m.
- 속도 제한 45°/s, 제어 50 Hz(`config.json`). 서보는 토크 제한이 있는 위치 제어로 모사합니다.

## 코드에서 쓰기 (`run_lamp.py`의 `Lamp`)
```python
from run_lamp import Lamp
lamp = Lamp(cad=True)
lamp.reset()                               # 0도에서 시작
lamp.set_target(q)                         # 목표 각도 4개(라디안). 범위 밖은 잘림
lamp.tick()                                # 제어 1주기(0.02초) 진행
lamp.data.qpos                             # 현재 각도 4개(라디안)
lamp.data.actuator_force                   # 서보 토크(N·m)
lamp.axis()                                # LED 광축 단위벡터(월드)
lamp.data.site("emitter").xpos             # LED 위치(m)
lamp.data.site("camera_site").xpos         # 카메라 위치(m)
lamp.aim((x, y, z))                        # 점 조준 -> (관절 목표, 각도 오차 deg)
lamp.contacts()                            # 충돌 중인 부품 이름 목록
lamp.set_hand((x, y, z), yaw)              # 손 옮기기(m, rad)
lamp.get_hand()                            # (위치, yaw)
rgb = lamp.camera_image()                  # 헤드 카메라 (480, 640, 3) RGB
lamp.save_ppm(rgb, "a.ppm")                # 이미지 저장
```

## 하드웨어 v7 + 13 LED 어댑터 v12 (3D 프린트 파일)
| 조립 | 관절 시연 | 헤드 카메라 + 가짜 인식 |
|---|---|---|
| ![조립](docs/img/assembly_orbit.gif) | ![관절 시연](docs/img/motion_demo.gif) | ![헤드 카메라](docs/img/head_camera.gif) |

![부품 모음](docs/img/parts_overview.png)

부품별 그림: `docs/img/parts/` (크기와 속 찬 PLA 무게 표시). 그림과 GIF는 v6 때 만든 것이라 01 베이스와 J1 높이가 v7과 조금 다르다.

v7 상태: 전 파트 출력 후 실제 MG996R과 금속 혼으로 조립 완료 (J1 스페이서 4.3 mm: 턴테이블이 미끄럼 링에 얹혀 흔들림이 줄어듦, J2 스페이서 없음). 서보 영점과 구동 시험은 아직.

| 경로 | 내용 |
|---|---|
| `hardware/lamp_assembly.step` | 전체 조립, v12 (Fusion 360 등에서 열기) |
| `hardware/parts_print/` | 출력 파트 STEP (01 ~ 12, 13 LED 어댑터 핀 안쪽·바깥 2종) |
| `hardware/stl_print/` | 출력 파트 STL (슬라이서용, 조립 위치 그대로라 방향은 슬라이서에서 돌림). 13은 출력 자세로 저장, 홈 여유 0.15 / 0.25 / 0.35 mm × 핀 안쪽·바깥 6종 |
| `hardware/extras/` | J1 스페이서 STL (0.5 ~ 3, 4.3, 4.8, 5.3 mm). 실제 조립은 4.3 mm (4.8 mm는 턴테이블이 혼에 매달려 흔들림) |
| `hardware/parts_reference/` | 서보(실측 치수), 금속 혼, 카메라, Pi, 나사 등 위치 확인용 (출력 안 함) |
| `hardware/dummy/` | MG996R + 금속 혼 더미 (일체형, 분리형) |

- 파트 번호: 01 베이스, 02 J1 하우징, 03 턴테이블, 04 기둥, 05 J2 브래킷, 06 암, 07 손목 마운트, 08 무게추 홀더, 09 헤드, 10 Pi 받침, 11 J2 핀, 12 손목 브래킷, 13 LED 어댑터.
- 13 LED 어댑터 (v12): HW-269 LED 모듈을 헤드(09)에 붙이는 슬라이드식 어댑터. 헤드 보스에 M3×8 2개로 고정하고 기판은 레일에 밀어 넣은 뒤 테이프로 고정. 기판 뒷면 납땜(약 2.5 mm)을 피하도록 뒷면 공간 3.5 mm. 장착 결과는 아직 확인 안 함.
- 혼: MG996R은 금속 원형 혼 25T (Ø20, 판 2.5, 서보 쪽 돌출 Ø9, 전체 4.5, M3 탭 4개 간격 14). 모델: `hardware/parts_reference/metal_horn_25t_20mm.step`. SG90은 동봉 양날 혼(양면테이프).
- CAD 다시 만들기: `pip install -r requirements-cad.txt` 후 `python cad_lamp.py --quick` (STEP/STL은 `cad/step`, `cad/stl`에 생성되고 git에는 올라가지 않음. `--quick` 없이 실행하면 전체 간섭 검사까지 약 10분).

### MG996R 실측값 (v7에 반영)
| 항목 | 값 (서보 바닥 기준, mm) |
|---|---|
| 몸체 가로 x 폭 | 40.7 x 20 |
| 귀 밑면 | 30 (귀 두께 2, 귀 위 경사 1) |
| 몸체 윗면 | 40.7 |
| 금속 혼을 끼운 혼 바깥면 | 47 |
| 서보 선 | 축 쪽 끝 바닥에서 나옴 |
| 축 위치 | 몸체 끝에서 약 10.3 (데이터시트 도면 비율, 실측 아님) |

### 나사
![나사 정리](docs/img/screws_overview.png)

| 나사 | 개수 | 위치 |
|---|---:|---|
| M3x8 | 28 | 서보 귀 4+4, 02 → 01 4, 04 → 03 4, 05 → 04 4, 11 핀 → 05 2 (8 mm 초과 시 06에 닿음), 06 ↔ 07 2, 08 무게추 3, J4 헤드 축 1 |
| M3x15 (머리 Ø5 이하) | 8 | J1: 03 → 4.3 mm 스페이서 → 금속 혼 4, J2: 06 → 금속 혼 4 |
| M2 (또는 SG90 동봉 나사) | 4 | 카메라 → 09 |
| 서보 동봉 가운데 나사 | 4 | 서보마다 1 |

### v6 → v7 변경
| 파트 | 변경 |
|---|---|
| 01 베이스 | MG996R 실측(몸체 40.7)에 맞춰 서보를 베이스 홈에 4.2 mm 묻음(몸체 윗면과 02 천장 사이 1.5 mm). 서보 선 길: 축 쪽 기둥 안쪽 세로 홈 → 서보 옆 홈 → 02 벽 밑 → 베이스 가장자리 |
| 03 턴테이블 | J1 혼 나사(M3x15) 머리 자리 1.5 mm |
| 05 J2 브래킷 | 서보 고정 벽 12 → 10 mm (서보가 팔 쪽으로 2 mm 더) |
| 06 암 | J2 혼 나사(M3x15) 머리 자리. 나사 끝이 서보 윗면에 닿지 않는 깊이 |
| 14 J1 스페이서 | 기본 출력에서 제외, 두께별 `extras`로 이동 |

### J1 조립 순서
| 벌려 놓은 모습 | 단면 |
|---|---|
| ![J1 분해](docs/img/j1_assembly/j1_exploded.png) | ![J1 단면](docs/img/j1_assembly/j1_section.png) |

1. 서보를 01 베이스 홈에 넣고(선은 축 쪽 기둥 안쪽 홈 → 옆 홈), 귀를 M3x8 4개로 고정
2. 서보를 90°로 맞추고 금속 혼을 끼운 뒤 서보 가운데 나사를 조임
3. 02 하우징을 덮고(선은 하우징 벽 밑 홈) M3x8 4개로 베이스에 고정
4. 하우징 위에 미끄럼 링(1 mm), 혼 위에 4.3 mm 스페이서를 놓고 03 턴테이블을 얹음
5. 03 위에서 M3x15 4개로 턴테이블 → 스페이서 → 혼 고정

### J2 조립 순서
![J2 조립 순서](docs/img/j2_assembly/j2_steps_overview.png)

1. 금속 혼(노랑)을 06 암(주황)에 M3x15 4개로 고정 (책상 위에서, 스페이서 없음. 그림의 나사 길이는 v6 기준)
2. 06(+혼)을 05 브래킷(파랑) 두 벽 사이에 위에서 넣음
3. 11 핀(회색)을 바깥에서 밀어 넣고 M3x8 2개로 05에 고정. 06이 핀에 걸려 혼자 버팀
4. 서보를 90°로 맞추고 팔을 수평으로 둔 채, 서보(검정)를 바깥에서 주머니로 밀어 혼 톱니에 꽂음. 귀 M3x8 4개
5. 11 핀 가운데 구멍으로 드라이버(빨강)를 넣어 서보 가운데 나사 조임

단계별 큰 그림: `docs/img/j2_assembly/j2_step1.png` ~ `j2_step5.png`, 단면과 축 방향 분해도: `j2_section.png`, `j2_exploded_axis.png`.

### Pi 받침 (10) 장착
| Pi 떼어 놓은 모습 | 묶은 모습 | 받침 끼우는 순서 |
|---|---|---|
| ![Pi 분해](docs/img/pi_mount/pi_mount_exploded.png) | ![Pi 장착](docs/img/pi_mount/pi_mount_assembled.png) | ![받침 끼우기](docs/img/pi_mount/pi_plate_insert.png) |

1. 받침은 기둥 뒷면(팔 반대쪽) 도브테일 레일에 위에서 내려 끼운다. 05 브래킷이 이미 붙어 있으면 05(서보, 팔 포함)를 M3x8 4개를 풀어 들어 올린 뒤 끼우고 다시 고정한다.
2. Pi를 세로로(긴 변 85 mm가 위아래) 받침 핀 4개(Ø2.4, 간격 49 x 58)에 꽂는다. 부품 면이 바깥쪽.
3. 받침 양쪽 홈 2쌍으로 케이블타이를 위아래 한 줄씩 감아 묶는다. 나사 없음.
4. 그림의 Pi는 단순한 상자 모양이라 단자 위치는 실제와 다르다.

### 05 J2 브래킷 (v5 그림)
| 서보가 붙는 면 | 조립 상태 (11 핀 고정 방식 이전) |
|---|---|
| ![05 서보 면](docs/img/05_j2_bracket_servo_side.png) | ![05 조립](docs/img/05_j2_bracket_assembled.png) |

## 실제 하드웨어와 다른 점 (꼭 읽기)
- **서보 각도 변환은 미정입니다.** 실물은 서보 가운데(보통 90°, 1500 µs)가 시뮬의 0°가 되도록 혼을 달 예정이지만, **서보마다 + 방향이 위 표와 반대일 수 있습니다.** 실물에서 관절마다 부호를 확인하세요.
- **카메라 보정 안 됨:** 카메라 모듈 3(표준) 도면의 수직 화각 41°를 썼습니다. 시뮬 영상은 모든 관절 0일 때 **위쪽이 앞(팔 반대쪽)** 입니다. 렌즈 왜곡, 실제 해상도와 비율, 실물 영상 방향은 확인해야 합니다.
- **LED:** HW-269 모듈과 13 LED 어댑터 위치를 반영했습니다(v12). 밝기와 켜고 끄기는 모델링하지 않았습니다.
- **조명은 정성적입니다.** 밝기(lux)나 그림자 크기는 실제와 다릅니다.
- **서보 모델은 가정값입니다.** 게인, 마찰, 유격이 실제와 다르고, 토크 값은 경향만 보세요.
- 베이스는 책상에 고정된 것으로 계산합니다(넘어짐은 안 봄).
- 손은 단순한 모양(타원체 + 원기둥)이고, 손 인식(MediaPipe 등)은 들어 있지 않습니다.

## 파일
| 파일 | 내용 |
|---|---|
| `run_lamp.py` | 시뮬레이션, 창, 시험 |
| `lamp_model.py` | MuJoCo 모델(XML) 생성 |
| `config.json` | 관절 범위, 속도, 게인, 카메라/LED 설정 |
| `cad/` | 출력 파트 메시와 무게(설계 쪽에서 생성, 수정하지 말 것) |
| `example_api.py` | 코드 예제 |
| `sl_bridge/` | Embedded_System main C 제어기 연결 브리지 |
| `demo/` | 데모 앱 (`demo_follow_app.py`: main 제어기 손 추종) |
