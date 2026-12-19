# MuJoCo 기반 4축 전동 스탠드 시뮬레이션

LED 및 카메라를 탑재한 4축 전동 스탠드의 MuJoCo 기반 시뮬레이션 환경입니다. 실제 제작에 사용한 CAD 형상과 부품별 설계 질량을 반영하였습니다.

- 질량 기준: 출력 파트는 CAD 체적 × PLA 1.24 g/cm³ (100% 인필 가정), 구매 부품은 사양값(MG996R 55 g, SG90 9 g, Raspberry Pi 50 g 등). 실측 질량 아님
- 실물 제어 코드와 최종 보고서: [Embedded_System](https://github.com/rkdtjr/Embedded_System)
- 설계 배경: `adaptive_lamp_mujoco_spec.md`, 렌더링: `renders/`
- 코딩 에이전트(Codex 등) 지침: `AGENTS.md`

## 개발 환경 구성
Python 3.10 이상.
```
python -m venv .venv
.venv\Scripts\activate            # macOS/Linux: source .venv/bin/activate
pip install -r requirements.txt
```

## 실행 방법
```
python run_lamp.py --cad --demo     # 창 + 슬라이더, 자동 시연
python run_lamp.py --cad            # 창 + 슬라이더
python run_lamp.py --cad --check    # 화면 없이 모델 확인
python run_lamp.py --cad --motor    # 화면 없이 관절별 왕복 시험
python example_api.py               # Python API 예제
python example_perception.py        # 모의 인식 데이터(MediaPipe/YOLO 형식) 예제
```
- 뷰어 조작: 왼쪽 드래그 회전, 오른쪽 드래그 이동, 휠 확대. 제어 창의 `카메라 전환`으로 헤드 카메라 시점 전환
- macOS에서는 GUI 모드를 `mjpython run_lamp.py --cad`로 실행 (MuJoCo 제약). Headless 모드는 `python`으로 실행
- `--cad` 생략 시 단순화된 기구 모델로 실행. 실행 속도는 빠르나 형상과 질량은 근사값
- GUI 모드 실행 시 관절 각도, 토크, 광축을 `run_log.csv`에 기록

## 손 모델 및 카메라 제어
- 손 모델 위치 및 자세 설정: 제어 창의 손 슬라이더(X, Y, 높이, Yaw) 또는 뷰어에서 손 더블클릭 후 Ctrl + 오른쪽 드래그
- 손 모델에 의한 광원 차폐 및 그림자 생성을 구현하였으며, 스탠드와 손 모델 간 충돌은 고려하지 않음
- 헤드 카메라 영상: 제어 창 하단에 실시간 표시. 메인 뷰어 시점 전환은 `카메라 전환`
- Python API: `lamp.set_hand(...)`, `lamp.camera_image()` (아래 Python API 및 `example_api.py` 참고)
- 모의 인식 데이터(Mock Perception): `fake_perception.py`가 시뮬레이션 정답 자세로부터 손 21점(MediaPipe 형식)과 물체 Bounding Box(YOLO 형식)를 생성. 제어 창의 `인식 결과 표시`로 확인. 상세 내용은 `AGENTS.md`

## main 제어기 연결 (`sl_bridge/`, `demo/`)
[Embedded_System](https://github.com/rkdtjr/Embedded_System) main 브랜치의 C 제어기(`shadowless_control.c`, 수정 없음)를 시뮬레이션 모델에 연결합니다. 손 모델 위치를 변경하면 제어기가 4축 목표 각도를 계산하고, 관절 슬라이더에 제어기 출력을 표시합니다.
```
cd sl_bridge && gcc -std=gnu99 -O2 -o sim_bridge sim_bridge.c shadowless_control.c -lm && cd ..   # Windows는 -o sim_bridge.exe
python demo/demo_follow_app.py --cad      # 손 슬라이더 + main 제어기
python demo/demo_app.py --cad             # 관절 슬라이더만 (데모 시점)
```
- 브리지 입출력 형식과 main 제어기 갱신 방법: `sl_bridge/README.md`
- 초기 손 위치: 헤드 카메라 하단 책상 위 (작업점 약 (240, 0) mm)
- 헤드 카메라 시야(수직 화각 41°) 밖의 손은 검출 불가

검증 결과 (2026-12-17~18, main `338b81b` 제어기, 고정·이동 손)

| 조건 | 조준 오차 | 램프–작업점 거리 (목표 320 mm) |
|---|---|---|
| 손 고정 2개 위치, 12 s | 0.4°, 0.7° | 324, 313 mm |
| 3~4 cm/s로 4개 지점 연속 이동 | ≤ 0.7°, 추적 손실 0회 | 286 ~ 323 mm |
| 손 슬라이더 경로 (Y +100, X +80, Y −220 mm, 회전 −60°) | 0.3 ~ 1.0° | 281 ~ 304 mm |

- 손 모델 15 cm 순간 이동 시 헤드 카메라 시야 이탈로 추적 실패
- 손이 정면에 있어도 J1이 약 −50° 회전. 추정 원인: `sl_plan_base_pose`가 사선 조명 자세를 선택

## 관절 구성 및 좌표계

| 관절 | 서보 | 움직임 | 축 | 범위 | + 방향 |
|---|---|---|---|---|---|
| J1 | MG996R | 베이스 Yaw | 수직 | ±90° | 위에서 볼 때 반시계 (+X → +Y) |
| J2 | MG996R | 암 Pitch | 수평 | −30 ~ +45° | 암 상승 |
| J3 | SG90 | 헤드 Roll | 암 방향 | ±60° | 광축이 +Y(좌측)로 기울어짐 |
| J4 | SG90 | 헤드 Pitch | 수평 | ±60° | 광축이 +X(전방)로 기울어짐 |

- 전 관절 0°: 암 수평, LED와 카메라 광축 연직 하방
- J3 = 0°, J4 = −J2 조건에서 J1, J2 값과 관계없이 광축 연직 하방 유지
- 좌표계: 책상 면 z = 0, 전방 +X, 좌측 +Y, 상방 +Z. J2 축 높이 0.28 m, J2–손목 축 0.23 m
- 단위: Python API는 m, rad. 제어 창 슬라이더와 `sl_bridge` 입출력은 deg
- 속도 제한 45°/s, 제어 주기 50 Hz (`config.json`). 서보는 토크 제한이 있는 위치 제어로 모사

## Python API (`run_lamp.py`의 `Lamp`)
```python
import numpy as np
from run_lamp import Lamp

lamp = Lamp(cad=True)
lamp.reset()                               # 전 관절 0 rad
q = np.radians([20, 10, 0, -10])           # J1~J4 목표 각도 (rad)
lamp.set_target(q)                         # 관절 가동 범위로 제한, 속도 제한 45°/s 적용
lamp.tick()                                # 제어 1주기(0.02 s) 진행
lamp.data.qpos                             # 현재 각도 4개(라디안)
lamp.data.actuator_force                   # 서보 토크(N·m)
lamp.axis()                                # LED 광축 단위벡터(월드)
lamp.data.site("emitter").xpos             # LED 위치(m)
lamp.data.site("camera_site").xpos         # 카메라 위치(m)
lamp.aim((x, y, z))                        # 점 조준 → (관절 목표 rad, 조준 오차 deg)
lamp.contacts()                            # 접촉 중인 부품 이름 목록
lamp.set_hand((x, y, z), yaw)              # 손 모델 위치(m) 및 Yaw(rad) 설정
lamp.get_hand()                            # (위치, yaw)
rgb = lamp.camera_image()                  # 헤드 카메라 (480, 640, 3) RGB
lamp.save_ppm(rgb, "a.ppm")                # 이미지 저장
```

## 하드웨어 설계 및 제작 파일 (v7, 13 LED 어댑터 v12)
| 조립 | 관절 시연 | 헤드 카메라 + 모의 인식 |
|---|---|---|
| ![조립](docs/img/assembly_orbit.gif) | ![관절 시연](docs/img/motion_demo.gif) | ![헤드 카메라](docs/img/head_camera.gif) |

![부품 모음](docs/img/parts_overview.png)

- 부품별 그림: `docs/img/parts/` (치수, PLA 기준 100% 인필 가정 질량 표시)
- 그림과 GIF는 v6 기준. 01 베이스와 J1 높이가 v7과 일부 다름
- v7 제작 상태: 전 파트 출력 후 MG996R 및 금속 혼으로 조립 완료, 실물 구동 및 시연 수행
  - J1 스페이서 4.3 mm 적용: 턴테이블이 미끄럼 링에 지지되어 흔들림 감소
  - J2 스페이서 미사용

| 경로 | 내용 |
|---|---|
| `hardware/lamp_assembly.step` | 전체 조립, v12 (Fusion 360 등에서 열기) |
| `hardware/parts_print/` | 출력 파트 STEP (01 ~ 12, 13 LED 어댑터 핀 안쪽·바깥 2종) |
| `hardware/stl_print/` | 출력 파트 STL. 01 ~ 12는 조립 좌표 그대로 저장되어 슬라이서에서 출력 방향 조정 필요. 13은 출력 자세로 저장, 홈 공차 0.15 / 0.25 / 0.35 mm × 핀 안쪽·바깥 6종 |
| `hardware/extras/` | J1 스페이서 STL (0.5 ~ 3, 4.3, 4.8, 5.3 mm). 실제 조립은 4.3 mm (4.8 mm 적용 시 턴테이블이 혼에만 지지되어 흔들림 발생) |
| `hardware/parts_reference/` | 서보(실측 치수), 금속 혼, 카메라, Pi, 나사 등 배치 확인용 참조 형상 (출력 대상 아님) |
| `hardware/dummy/` | MG996R + 금속 혼 더미 (일체형, 분리형) |

- 파트 번호: 01 베이스, 02 J1 하우징, 03 턴테이블, 04 기둥, 05 J2 브래킷, 06 암, 07 손목 마운트, 08 무게추 홀더, 09 헤드, 10 Pi 받침, 11 J2 핀, 12 손목 브래킷, 13 LED 어댑터.
- 13 LED 어댑터 (v12): HW-269 LED 모듈을 09 헤드에 장착하는 슬라이드식 어댑터
  - 헤드 보스에 M3×8 2개로 고정, 기판은 레일에 삽입 후 테이프로 고정
  - 기판 뒷면 납땜부(약 2.5 mm) 간섭 방지를 위해 후면 여유 3.5 mm 확보
  - 실물 장착 미검증
- 혼: MG996R은 금속 원형 혼 25T (Ø20, 판 두께 2.5, 서보 측 돌출 Ø9, 전체 높이 4.5, M3 탭 4개 간격 14). 모델: `hardware/parts_reference/metal_horn_25t_20mm.step`. SG90은 동봉 양날 혼을 양면테이프로 고정
- CAD 재생성: `pip install -r requirements-cad.txt` 후 `python cad_lamp.py --quick`
  - STEP/STL은 `cad/step`, `cad/stl`에 생성되며 git 관리 대상 아님
  - `--quick` 생략 시 전체 간섭 검사 포함, 약 10분 소요

### MG996R 실측값 (v7에 반영)
| 항목 | 값 (서보 바닥 기준, mm) |
|---|---|
| 몸체 가로 x 폭 | 40.7 x 20 |
| 장착 탭 하면 | 30 (탭 두께 2, 탭 상부 경사 1) |
| 몸체 윗면 | 40.7 |
| 금속 혼을 끼운 혼 바깥면 | 47 |
| 서보 케이블 | 출력축 측 끝단 하부에서 인출 |
| 축 위치 | 몸체 끝에서 약 10.3 (데이터시트 도면 비율, 실측 아님) |

### 체결 부품 사양
![나사 정리](docs/img/screws_overview.png)

| 나사 | 개수 | 위치 |
|---|---:|---|
| M3x8 | 28 | 서보 장착 탭 4+4, 02 → 01 4, 04 → 03 4, 05 → 04 4, 11 핀 → 05 2 (8 mm 초과 시 06과 간섭), 06 ↔ 07 2, 08 무게추 3, J4 헤드 축 1 |
| M3x15 (머리 Ø5 이하) | 8 | J1: 03 → 4.3 mm 스페이서 → 금속 혼 4, J2: 06 → 금속 혼 4 |
| M2 (또는 SG90 동봉 나사) | 4 | 카메라 → 09 |
| 서보 동봉 가운데 나사 | 4 | 서보마다 1 |

### 설계 변경 사항 (v6 → v7)
| 파트 | 변경 |
|---|---|
| 01 베이스 | MG996R 실측 높이(몸체 40.7)에 맞춰 서보를 베이스 홈에 4.2 mm 매립 (몸체 상면과 02 천장 간격 1.5 mm). 서보 케이블 경로: 출력축 측 기둥 내측 세로 홈 → 서보 측면 홈 → 02 벽 하단 → 베이스 가장자리 |
| 03 턴테이블 | J1 혼 나사(M3x15) 헤드 카운터보어 1.5 mm |
| 05 J2 브래킷 | 서보 고정 벽 12 → 10 mm (서보를 암 방향으로 2 mm 이동) |
| 06 암 | J2 혼 나사(M3x15) 헤드 카운터보어. 나사 끝단이 서보 상면과 간섭하지 않는 깊이 |
| 14 J1 스페이서 | 기본 출력 목록에서 제외, 두께별 파일을 `extras`로 이동 |

### J1 조립 순서
| 분해도 | 단면도 |
|---|---|
| ![J1 분해](docs/img/j1_assembly/j1_exploded.png) | ![J1 단면](docs/img/j1_assembly/j1_section.png) |

1. 서보를 01 베이스 홈에 삽입 (케이블은 출력축 측 기둥 내측 홈 → 측면 홈), 장착 탭을 M3x8 4개로 고정
2. 서보를 90°로 설정하고 금속 혼 장착 후 서보 중앙 나사 체결
3. 02 하우징 장착 (케이블은 하우징 벽 하단 홈), M3x8 4개로 베이스에 고정
4. 하우징 상면에 미끄럼 링(1 mm), 혼 상면에 4.3 mm 스페이서를 놓고 03 턴테이블 안착
5. 03 상면에서 M3x15 4개로 턴테이블 → 스페이서 → 혼 체결

### J2 조립 순서
![J2 조립 순서](docs/img/j2_assembly/j2_steps_overview.png)

1. 금속 혼(노랑)을 06 암(주황)에 M3x15 4개로 고정 (스페이서 없음. 그림의 나사 길이는 v6 기준)
2. 06(혼 포함)을 05 브래킷(파랑) 양측 벽 사이에 상방에서 삽입
3. 11 핀(회색)을 외측에서 삽입하고 M3x8 2개로 05에 고정. 06 암을 핀으로 지지
4. 서보를 90°, 암을 수평으로 설정한 상태에서 서보(검정)를 외측에서 서보 장착부에 삽입하여 혼 스플라인에 결합. 장착 탭을 M3x8 4개로 고정
5. 11 핀 중앙 구멍으로 드라이버(빨강)를 삽입하여 서보 중앙 나사 체결

단계별 확대 그림: `docs/img/j2_assembly/j2_step1.png` ~ `j2_step5.png`, 단면도 및 축 방향 분해도: `j2_section.png`, `j2_exploded_axis.png`

### Pi 받침 (10) 장착
| 분해도 | 장착 상태 | 받침 삽입 순서 |
|---|---|---|
| ![Pi 분해](docs/img/pi_mount/pi_mount_exploded.png) | ![Pi 장착](docs/img/pi_mount/pi_mount_assembled.png) | ![받침 끼우기](docs/img/pi_mount/pi_plate_insert.png) |

1. 받침을 기둥 후면(암 반대측) 도브테일 레일에 상방에서 삽입. 05 브래킷이 장착된 상태이면 M3x8 4개를 풀어 05(서보, 암 포함)를 분리한 뒤 삽입하고 재고정
2. Pi를 세로 방향(장변 85 mm가 상하)으로 받침 핀 4개(Ø2.4, 간격 49 × 58)에 장착. 부품 실장면이 외측
3. 받침 양측 홈 2쌍에 케이블타이를 상하 1줄씩 체결. 나사 미사용
4. 그림의 Pi는 단순화된 형상으로 커넥터 위치는 실물과 다름

### 05 J2 브래킷 (v5 그림)
| 서보 장착면 | 조립 상태 (11 핀 고정 방식 적용 이전) |
|---|---|
| ![05 서보 면](docs/img/05_j2_bracket_servo_side.png) | ![05 조립](docs/img/05_j2_bracket_assembled.png) |

## 실제 하드웨어와의 차이 및 한계
- **관절 각도:** 실물 서보 각도 = 90° + 부호 × 시뮬레이션 관절 각도. 부호는 J1 +1, J2 −1, J3 +1, J4 +1 (Embedded_System main `src/control/shadowless_ctrl.c`의 `JOINT_SIGN`). 서보별 영점 오차는 미반영
- **카메라:** Camera Module 3(표준) 도면의 수직 화각 41° 적용. 전 관절 0°에서 영상 상단이 전방(암 반대측). 카메라 내부 파라미터, 렌즈 왜곡, 실제 해상도 및 영상 방향에 대한 보정 미수행
- **LED:** HW-269 모듈 및 13 LED 어댑터 위치 반영 (v12). 밝기 제어 및 점등 상태 미구현
- **광원:** 그림자 및 조명 분포의 정성적 시각화. 실제 조도(lux)와의 정량적 비교 불가
- **서보모터:** 게인, 마찰 및 유격에 가정값 적용. 토크 값은 정성적 비교에만 활용
- **질량:** 출력 파트는 100% 인필 가정 설계 질량으로, 실제 인필 비율에 따른 차이 존재
- **베이스:** 책상에 고정된 상태로 모델링. 전도 현상 미고려
- **손 모델:** 단순화된 기하 형상(타원체 + 원기둥) 사용. 실제 손 인식 모델(MediaPipe 등) 미적용

## 주요 파일 구성
| 파일 | 내용 |
|---|---|
| `run_lamp.py` | 시뮬레이션, GUI, 시험 모드 |
| `lamp_model.py` | MuJoCo 모델(XML) 생성 |
| `config.json` | 관절 범위, 속도, 게인, 카메라/LED 설정 |
| `cad/` | 출력 파트 메시 및 질량 (`cad_lamp.py`로 생성, 직접 수정 금지) |
| `example_api.py` | Python API 예제 |
| `sl_bridge/` | Embedded_System main C 제어기 연결 브리지 |
| `demo/` | 데모 앱 (`demo_follow_app.py`: main 제어기 기반 손 추종) |
