# AGENTS.md

코딩 에이전트(Codex 등)용 지침. 사람용 설명은 `README.md`, 설계 배경은 `adaptive_lamp_mujoco_spec.md`.

## 프로젝트
LED와 카메라(Raspberry Pi Camera Module 3)가 헤드에 달린 4축 전동 스탠드. 3D 프린트 실물이 있고,
이 저장소는 그 MuJoCo 시뮬레이션이다. 목표는 **제어/비전 소프트웨어 개발**(예: 손 인식으로 그림자를 피해 비추기).
실물: Raspberry Pi(상위 제어, 비전), 서보 4개(J1·J2 MG996R, J3·J4 SG90), 서보 드라이버(PCA9685 예정),
LED Keyes KS0010(3W, 3.3~5 V, 약 700~750 mA, 빛 퍼짐 140°, 디지털 핀으로 켜고 끔).

## 환경과 확인 명령
```
python -m venv .venv && .venv\Scripts\activate      # macOS/Linux: source .venv/bin/activate
pip install -r requirements.txt                      # mujoco==4.0.1, numpy==2.5.5
python run_lamp.py --cad --check     # 모델 로드, 중립 자세, 부호 확인 (화면 없음, 수 초)
python run_lamp.py --cad --motor     # 관절별 왕복: 토크, 추종 오차 (화면 없음)
python run_lamp.py --cad --sweep     # 135자세 + 연속 동작, 충돌/토크 -> sweep_report.csv
python example_api.py                # API 예제: 관절, 손, 카메라 이미지(.ppm) 저장
python example_perception.py         # 가짜 인식(MediaPipe/YOLO 형식) 예제 -> perception.ppm
```
- 코드를 바꾼 뒤에는 최소 `--cad --check`와 `example_api.py`를 돌려 통과를 확인한다. 관절이나 제어를 바꿨다면 `--motor`, `--sweep`도 돌린다.
- 창 모드(`python run_lamp.py --cad --demo`)는 디스플레이가 필요하다. 헤드리스 환경에서는 실행하지 말 것.
- Linux 헤드리스에서 카메라 렌더링: `MUJOCO_GL=egl`(또는 `osmesa`)를 설정.
- macOS 창 모드는 `mjpython`으로 실행해야 한다.

## 팀원 안내 (처음 저장소를 연 팀원에게 에이전트가 먼저 할 일)
팀원이 "뭐부터 하면 돼?", "설명해줘"처럼 물으면, 또는 대화의 첫 작업이면 아래 순서로 **짧게** 안내한다.
코드를 바로 고치지 말고, 각 단계에서 팀원의 결정이 필요한 것은 물어본다.

1. **프로젝트 3줄 설명:** 헤드에 LED와 카메라가 달린 4축 스탠드. 카메라로 손(MediaPipe)과 작업 대상(YOLO)을 찾고,
   손이 빛을 가려 생기는 그림자가 줄어들도록 스탠드 자세를 정하는 것이 목표. 하드웨어가 아직 없어서 이 시뮬에서 먼저 개발한다.
2. **환경 확인:** 설치 후 `--cad --check`, `example_api.py`, `example_perception.py`를 실행해 결과를 보여 준다.
   디스플레이가 있으면 `python run_lamp.py --cad --demo`로 창(손 슬라이더, 카메라 화면, 인식 결과 표시)을 띄우게 안내한다.
3. **데이터 흐름 설명:** 카메라 영상 → 인식(지금은 `fake_perception.py`가 정답을 MediaPipe/YOLO 형식으로 대신 만듦)
   → **위치 결정 알고리즘(팀이 만들 부분)** → `lamp.set_target(q)` → 서보.
4. **팀이 정하고 만들 것 (순서 제안):**
   1. **그림자 지표 정의와 구현:** 무엇을 "그림자"로 볼지(작업 대상 윗면? 손 주변 영역? 빛 범위 밖은?), 어떻게 셀지,
      점수를 어떻게 합칠지(그림자 + 움직인 양 + 빛 범위 등)를 팀이 정한다. 이 저장소에는 정해진 지표가 없다.
      시뮬 재료: `lamp.data.site("emitter").xpos`(LED 위치), `lamp.axis()`(광축), `lamp.cfg["led_half_angle_deg"]`(빛 반각),
      `mujoco.mj_ray(...)`(광선이 무엇에 처음 맞는지), 손/작업대 정답 위치(`fp.hands()[0]["world"]`, `fp.objects()[0]["world"]`).
      실물에는 정답 3D 위치가 없다. 평가용 지표는 정답을 쓸 수 있고, 실물에서 돌아갈 알고리즘의 입력은 인식 결과와 관절 각도다.
   2. **시나리오(시험 세트):** 손 위치/방향을 시간에 따라 바꾸는 시나리오 몇 개(`lamp.set_hand`)를 만들어 같은 조건으로 반복 비교.
   3. **위치 결정 알고리즘 v0:** 단순한 규칙(예: 손 반대쪽으로 LED를 기울이기)부터. 입력은 인식 결과(`hands()`, `objects()`)와
      현재 관절, 출력은 관절 목표 4개. `run_lamp.py`에 넣지 말고 별도 모듈(예: `planner.py`)로.
   4. **견고성:** `FakePerception(noise_px=..., drop_prob=...)`로 인식 노이즈/실패를 넣어도 알고리즘이 흔들리지 않는지.
   5. **실물 이식 준비:** 서보 드라이버(PCA9685) 인터페이스, 관절별 부호/오프셋/범위 설정 파일, 실제 MediaPipe/YOLO 연결.
5. 팀원이 고른 과제부터 진행한다. 결과(지표 값, 그림)를 보여 줄 때는 어떤 조건(손 위치, 노이즈)에서 나온 값인지 함께 적는다.

## 헤드 카메라 이미지 보는 법
1. **창 모드:** `python run_lamp.py --cad` 를 실행하면 "스탠드 제어" 창 아래에 헤드 카메라 화면(320x240, 약 10 fps)이
   실시간으로 나온다. 큰 뷰어 화면을 카메라 시점으로 바꾸려면 제어 창의 `카메라 전환` 버튼(다시 누르면 자유 시점).
2. **코드(화면 없음):** `rgb = lamp.camera_image()` → `(480, 640, 3) uint8 RGB`. 크기는 `camera_image(320, 240)`처럼 지정.
   저장은 `lamp.save_ppm(rgb, "a.ppm")`(추가 라이브러리 불필요) 또는 PIL/OpenCV(`cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR)` 후 저장).
3. **예제:** `python example_api.py` → `camera_no_hand.ppm`, `camera_with_hand.ppm` 생성. 에이전트는 이 파일을 PNG로 바꿔 직접 보고 확인할 수 있다.
- 카메라 이름 `head_camera`, 위치 사이트 `camera_site`. 렌즈 아래 방향(모든 관절 0이면 -Z)을 본다. 수직 화각 41°.
- 영상 방향: 모든 관절 0일 때 **영상 위쪽 = 앞(+X, 팔 반대쪽)**, 영상 오른쪽 = -Y. 실물 카메라는 FPC 커넥터가 팔 쪽(-X)을 향하게 달려 있고, 실물 영상 방향은 아직 확인 안 됨.
- 헤드리스 Linux에서는 `MUJOCO_GL=egl`(또는 `osmesa`) 필요. 창 모드와 같은 프로세스에서 렌더링할 때는 `viewer.lock()` 안에서 호출할 것(`gui()` 참고).

## 손 (사용자가 움직이는 장애물)
- MuJoCo mocap 물체 `hand`(손바닥 + 손가락 5 + 손목). 물리 충돌 없음: 빛을 가리고 그림자를 만들며 카메라에 보이기만 한다.
- 창 모드: 제어 창의 손 슬라이더(X, Y, Z mm, 회전 deg)로 옮기거나, 뷰어에서 손을 **더블클릭해 선택한 뒤 Ctrl + 오른쪽 드래그**.
- 코드: `lamp.set_hand((x, y, z), yaw)`(m, rad; yaw 0이면 손가락이 +X), `pos, yaw = lamp.get_hand()`. `lamp.reset()`은 손 위치를 유지한다.
- 시작 위치/방향은 `config.json`의 `hand_start_mm`, `hand_start_yaw_deg`(기본 180: 손가락이 스탠드 쪽, 손목이 앞), 끄려면 `"show_hand": false`.
- 실제 손 인식(MediaPipe 등)은 들어 있지 않다. 카메라 이미지에서 손을 찾는 코드는 이 시뮬 이미지로 먼저 시험할 수 있지만, 모양이 단순해서 실제 손과 결과가 다를 수 있다.

## 가짜 인식 (`fake_perception.py`)
인식이 됐다고 치고, 시뮬의 정답 위치를 실물 인식기와 같은 형식으로 만든다. 알고리즘은 이 출력만 받도록 짜면 나중에 진짜 인식기로 바꿔 끼울 수 있다.
```python
from fake_perception import FakePerception, LANDMARK_NAMES
fp = FakePerception(lamp, width=640, height=480, noise_px=0.0, drop_prob=0.0,
                    object_mode="always", min_visible=0.3, seed=0)
hands = fp.hands()      # MediaPipe Hands 형식 목록(손 없거나 실패면 [])
objects = fp.objects()  # YOLO 형식 목록
img = fp.draw(lamp.camera_image(), hands, objects)   # 인식 결과를 그린 이미지
```
- `hands()[i]`: `landmarks` (21, 3) 정규화 [x, y, z] (MediaPipe와 같은 21점 순서, `LANDMARK_NAMES`), `pixels` (21, 2),
  `in_frame`/`visible` (21,) bool(화면 안 / 다른 물체에 안 가림), `handedness` "Right", `score`, `world` (21, 3) 정답 월드 좌표(m, 평가용).
- `objects()[i]`: `cls`, `conf`, `xyxy` 픽셀, `xyxyn` 정규화, `visible_ratio`, `world` 정답 중심(m, 평가용).
- `visible_ratio`: 물체 윗면 5x5 점 중 화면 안에 있고 다른 물체에 가리지 않은 점의 비율.
- `object_mode="always"`: 물체 일부라도 화면 안이면 검출(가려져도 검출). `object_mode="visible"`: `visible_ratio`가 `min_visible` 이상일 때만 검출. 창 모드 제어 창의 "YOLO 검출" 선택으로도 바꿀 수 있다.
- 좌표: 픽셀 원점 왼쪽 위, x 오른쪽, y 아래. z는 손목 기준 상대 깊이(근사). 손 21점은 단순한 시뮬 손 모양에 맞춘 근사 위치라 손가락이 굽지 않는다.
- `world` 값은 시뮬에만 있다. 실물에서 얻을 수 있는 값은 `landmarks`/`xyxy` 같은 화면 정보와 관절 각도다.
- 창 모드 제어 창의 "인식 결과 표시"로 카메라 화면 위에 점과 사각형을 볼 수 있다.

### 실제 MediaPipe / YOLO와의 차이
| 항목 | 이 시뮬 (`fake_perception.py`) | 실제 MediaPipe / YOLO |
|---|---|---|
| `landmarks` x, y | 이미지 폭/높이로 나눈 정규화 좌표. 화면 밖이면 0~1을 벗어남 | 같음 |
| `landmarks` z | 손목 기준 상대 깊이, 카메라에 가까울수록 음수. 정답 깊이로 계산(노이즈 없음, `noise_px`는 x, y에만 적용) | 같은 규칙. 2D 영상에서 추정한 값 |
| `world` | 시뮬 책상 기준 절대 좌표(m), 정답 | 없음. MediaPipe의 `hand_world_landmarks`는 손 중심 기준 좌표(m)로 다른 값 |
| `handedness` | 항상 "Right" | 입력을 좌우 반전(셀카) 영상으로 가정하고 판단. 반전하지 않은 영상에서는 왼손/오른손이 반대로 나옴 |
| `in_frame`, `visible` | 점마다 화면 안 여부, 다른 물체에 가려졌는지 여부 | 없음. 가려진 점도 추정 위치가 나옴 |
| 손 모양 | 타원체 + 원기둥, 손가락이 굽지 않음, 손 1개 | 실제 손 |
| 인식 실패 | `drop_prob` 확률로 프레임 전체가 실패, 손 점이 5개 미만으로 화면에 들어오면 실패 | 조명, 흐림, 가림, 손 일부만 보임 등에 따라 달라짐 |
| YOLO 검출 여부 | `always`: 화면 안이면 항상 / `visible`: 보이는 비율이 기준 이상일 때 | 가림 정도, 크기, 조명에 따라 확률적으로 달라짐 |
| YOLO `cls`, `conf` | `"object"`, 0.9 고정 | 학습한 모델의 클래스 이름과 신뢰도 |
| YOLO `visible_ratio`, `world` | 있음 | 없음 |
| 카메라 | 수직 화각 41°, 왜곡 없음, 영상 위쪽 = 앞(+X) | 실물 영상 방향, 왜곡, 화각은 아직 측정 안 됨 |

## 규칙 (바꾸지 말 것)
- 실행하지 않은 것을 "동작한다"고 보고하지 않는다. 실물 하드웨어에서 검증되지 않은 동작은 그렇다고 적는다.
- 단위: 미터, 라디안, 초, N·m (config.json만 mm/g/deg이고 `lamp_model.py`가 변환).
- 월드 좌표: 책상 z=0, 앞 +X, 왼쪽 +Y, 위 +Z. J2 축 (0, 0, 0.28), 손목 (0.23, 0, 0.28).
- 관절 순서와 범위(도): J1 [-90, 90] 수직축, J2 [-30, 45] 팔 상하, J3 [-60, 60] 손목 롤(팔 방향 축), J4 [-60, 60] 손목 피치.
- + 방향: J1 +X→+Y, J2 팔이 올라감, J3 빛이 +Y로, J4 빛이 +X로. 모두 0이면 빛과 카메라가 -Z(아래).
- `Lamp.tick()` = 제어 1주기(50 Hz, 0.02 s). 명령은 속도 제한(45°/s)을 거쳐 물리 스텝마다 보간된다. 이 보간을 없애면 인위적인 토크 피크가 생긴다.
- 사이트 이름: `emitter`(LED), `camera_site`, `head_pivot`. 카메라 이름: `head_camera`. 손 mocap 바디: `hand`. 외부 코드가 이 이름을 쓰니 바꾸지 말 것.

## 건드리지 말 것
- `cad/` (메시와 `cad_sim.json`): 실제 출력 파트에서 생성된 값. 형상/무게가 바뀌면 설계 쪽(저장소 소유자)이 다시 생성한다. 시뮬레이션 코드에서 우회하지 말 것.
- `hardware/`(출력용 STEP/STL), `cad_lamp.py`(CAD 생성 코드): 설계 쪽(저장소 소유자)이 관리한다. `cad_lamp.py`를 실행하면 `cad/mesh`, `cad/cad_sim.json`이 다시 만들어진다(build123d 필요, `requirements-cad.txt`).
- `config.json`의 기구 치수(링크 길이, 높이, 무게)는 실물에 맞춰져 있다. 제어 게인, 속도 제한은 바꿔도 되지만 이유를 커밋 메시지에 남길 것.

## 코드 구조
- `lamp_model.py`: config → MJCF 문자열. 단순 상자 모델(충돌 판정에 쓰임).
- `run_lamp.py`: `Lamp` 클래스(시뮬레이션 API), `cad_model()`(CAD 메시/질량 덮어쓰기), `check/motor/sweep`(시험), `gui`(tkinter 슬라이더 + MuJoCo 뷰어).
- `--cad`: 화면에는 CAD 메시, 질량/관성은 `cad/cad_sim.json`. 충돌은 여전히 단순 상자 형상으로 계산.
- 새 기능(비전, 상위 제어, 하드웨어 드라이버)은 `run_lamp.py`에 계속 덧붙이지 말고 별도 모듈로 만들어 `Lamp`를 import해서 쓸 것.

## 시뮬레이션과 실물의 차이
| 항목 | 시뮬 | 실물 상태 |
|---|---|---|
| 서보 | 토크 제한이 있는 위치 제어. 게인, 마찰, 유격은 가정값 | 각도 ↔ PWM 변환, 관절별 + 방향, 오프셋은 아직 측정 안 됨 |
| 카메라 | 수직 화각 41°(공식 도면 값), 왜곡 없음 | 왜곡, 해상도/비율, 영상 방향 측정 안 됨 |
| LED | 빛 퍼짐 140°(`led_half_angle_deg` 70), `emitter` 위치는 임시값. 밝기와 켜고 끄기는 모델링 안 됨 | Keyes KS0010, 모듈 미도착으로 장착 위치 미정. 약 700~750 mA라 GPIO 핀 전원으로는 부족 |
| 조명 | 렌더링 밝기는 정성적(lux 아님) | – |
| 베이스 | 책상에 고정된 것으로 계산(넘어짐 계산 없음) | – |
| 손 | 단순한 모양, 손 인식 모델 없음 | 실제 손, MediaPipe |
