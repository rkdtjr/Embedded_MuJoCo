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

## 하드웨어 (3D 프린트 파일)
`hardware/` 폴더가 현재 출력용 설계입니다(작업 폴더의 `fusion360_v5`와 같음).

| 경로 | 내용 |
|---|---|
| `hardware/lamp_assembly.step` | 전체 조립 (Fusion 360 등에서 열기) |
| `hardware/parts_print/` | 출력 파트 STEP 12개 |
| `hardware/stl_print/` | 출력 파트 STL 12개 (슬라이서용, 조립 위치 그대로라 방향은 슬라이서에서 돌림) |
| `hardware/parts_reference/` | 서보, 카메라, Pi, 나사 등 위치 확인용 (출력 안 함) |
| `hardware/dummy/` | MG996R 더미와 더미 혼 (끼워보기용) |

- 파트 번호: 01 베이스, 02 J1 하우징, 03 턴테이블, 04 기둥, 05 J2 브래킷, 06 암, 07 손목 마운트, 08 무게추 홀더, 09 헤드, 10 Pi 받침, 11 J2 핀, 12 손목 브래킷.
- 나사: M3 (서보 고정, 구조), J2/J1 혼 고정은 M3x12, 카메라 M2x8.
- CAD 다시 만들기: `pip install -r requirements-cad.txt` 후 `python cad_lamp.py --quick` (STEP/STL은 `cad/step`, `cad/stl`에 생성되고 git에는 올라가지 않음. `--quick` 없이 실행하면 전체 간섭 검사까지 약 10분).
- 05 J2 브래킷은 동봉 원형 혼(지름 20, 판 2.5 mm) 기준으로 서보 위치를 맞춘 판입니다.

### 05 J2 브래킷 (현재 판)
v3 대비: 서보 고정 벽 14 → 12 mm(서보가 팔 쪽으로 2 mm), 귀 닿는 면에 1.3 mm 홈(서보 귀 쪽 약 1 mm 돌기 자리).

| 서보가 붙는 면 | 조립 상태 |
|---|---|
| ![05 서보 면](docs/img/05_j2_bracket_servo_side.png) | ![05 조립](docs/img/05_j2_bracket_assembled.png) |

## 실제 하드웨어와 다른 점 (꼭 읽기)
- **서보 각도 변환은 미정입니다.** 실물은 서보 가운데(보통 90°, 1500 µs)가 시뮬의 0°가 되도록 혼을 달 예정이지만, **서보마다 + 방향이 위 표와 반대일 수 있습니다.** 실물에서 관절마다 부호를 확인하세요.
- **카메라 보정 안 됨:** 카메라 모듈 3(표준) 도면의 수직 화각 41°를 썼습니다. 시뮬 영상은 모든 관절 0일 때 **위쪽이 앞(팔 반대쪽)** 입니다. 렌즈 왜곡, 실제 해상도와 비율, 실물 영상 방향은 확인해야 합니다.
- **LED:** Keyes KS0010(3W, 빛 퍼짐 140°) 기준이지만 모듈이 아직 없어 장착 위치는 임시입니다. 밝기와 켜고 끄기는 모델링하지 않았습니다.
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
