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
```
- 코드를 바꾼 뒤에는 최소 `--cad --check`와 `example_api.py`를 돌려 통과를 확인한다. 관절이나 제어를 바꿨다면 `--motor`, `--sweep`도 돌린다.
- 창 모드(`python run_lamp.py --cad --demo`)는 디스플레이가 필요하다. 헤드리스 환경에서는 실행하지 말 것.
- Linux 헤드리스에서 카메라 렌더링: `MUJOCO_GL=egl`(또는 `osmesa`)를 설정.
- macOS 창 모드는 `mjpython`으로 실행해야 한다.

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

## 규칙 (바꾸지 말 것)
- 단위: 미터, 라디안, 초, N·m (config.json만 mm/g/deg이고 `lamp_model.py`가 변환).
- 월드 좌표: 책상 z=0, 앞 +X, 왼쪽 +Y, 위 +Z. J2 축 (0, 0, 0.28), 손목 (0.23, 0, 0.28).
- 관절 순서와 범위(도): J1 [-90, 90] 수직축, J2 [-30, 45] 팔 상하, J3 [-60, 60] 손목 롤(팔 방향 축), J4 [-60, 60] 손목 피치.
- + 방향: J1 +X→+Y, J2 팔이 올라감, J3 빛이 +Y로, J4 빛이 +X로. 모두 0이면 빛과 카메라가 -Z(아래).
- `Lamp.tick()` = 제어 1주기(50 Hz, 0.02 s). 명령은 속도 제한(45°/s)을 거쳐 물리 스텝마다 보간된다. 이 보간을 없애면 인위적인 토크 피크가 생긴다.
- 사이트 이름: `emitter`(LED), `camera_site`, `head_pivot`. 카메라 이름: `head_camera`. 손 mocap 바디: `hand`. 외부 코드가 이 이름을 쓰니 바꾸지 말 것.

## 건드리지 말 것
- `cad/` (메시와 `cad_sim.json`): 실제 출력 파트에서 생성된 값. 형상/무게가 바뀌면 설계 쪽(저장소 소유자)이 다시 생성한다. 시뮬레이션 코드에서 우회하지 말 것.
- `config.json`의 기구 치수(링크 길이, 높이, 무게)는 실물에 맞춰져 있다. 제어 게인, 속도 제한은 바꿔도 되지만 이유를 커밋 메시지에 남길 것.

## 코드 구조
- `lamp_model.py`: config → MJCF 문자열. 단순 상자 모델(충돌 판정에 쓰임).
- `run_lamp.py`: `Lamp` 클래스(시뮬레이션 API), `cad_model()`(CAD 메시/질량 덮어쓰기), `check/motor/sweep`(시험), `gui`(tkinter 슬라이더 + MuJoCo 뷰어).
- `--cad`: 화면에는 CAD 메시, 질량/관성은 `cad/cad_sim.json`. 충돌은 여전히 단순 상자 형상으로 계산.
- 새 기능(비전, 상위 제어, 하드웨어 드라이버)은 `run_lamp.py`에 계속 덧붙이지 말고 별도 모듈로 만들어 `Lamp`를 import해서 쓸 것.

## 시뮬레이션과 실물의 차이 (결과를 과장하지 말 것)
- 서보 각도 ↔ PWM 변환과 관절별 부호는 **실물에서 아직 확인 안 됨**. 하드웨어 코드에는 관절별 부호/오프셋/범위를 설정값으로 두고, 기본값을 확정된 것처럼 쓰지 말 것.
- 카메라: 수직 화각 41°(도면 값)만 반영. 왜곡, 실제 해상도/비율, 이미지 회전 방향은 미보정.
- LED: 빛 퍼짐 140°(`led_half_angle_deg` 70)만 반영. 모듈이 아직 없어 실제 장착 위치는 미정이고, 시뮬의 `emitter` 위치는 임시값. 밝기와 켜고 끄기(디지털 핀)는 모델링 안 됨.
- LED 전원: 750 mA라 GPIO 핀 전원으로는 안 된다. 하드웨어 코드는 신호 핀만 다루고 전원은 5 V 전원에서 직접 받는다고 가정할 것.
- 조명은 정성적(lux 아님). 서보 게인/마찰/유격은 가정값이라 토크는 경향만 의미가 있다.
- 베이스는 고정으로 계산(전도 미검토). 손은 단순한 모양이고 손 인식 모델은 포함되지 않음.
- 실행하지 않은 것을 "동작한다"고 보고하지 말 것. 실물 하드웨어에서 검증되지 않은 동작은 그렇다고 명시할 것.
