# sl_bridge: main 제어기 시뮬 연결

[Embedded_System](https://github.com/rkdtjr/Embedded_System) main 브랜치의 C 제어기(`src/control/shadowless_control.c`)를 MuJoCo 시뮬레이터에 연결하는 표준 입출력 브리지.

- `shadowless_control.c/.h`: main 원본 복사, 수정 없음. 복사한 커밋은 `FROM_MAIN_COMMIT.txt` (`338b81b`)
- `sim_bridge.c`: 시뮬 관절각으로 main과 같은 FK(`sl_forward_kinematics`, camera_yaw 180°)를 계산하고, 손을 640×480 / 수직 화각 41° 가상 헤드 카메라에 투영하여 관측값(작업점 픽셀, 손바닥 깊이, 손바닥 잘림, 조명축)을 만든 뒤 `sl_controller_step`에 입력
  - 손바닥 거리는 실물 Python의 손바닥 길이 기반 추정 대신 손바닥 5점의 카메라 깊이 평균 사용

## 빌드

```
cd sl_bridge
gcc -std=gnu99 -O2 -o sim_bridge sim_bridge.c shadowless_control.c -lm      # Windows는 -o sim_bridge.exe
```

## 입출력 형식

```
입력: S t q1 q2 q3 q4 valid  wx wy wz  ax ay az  p0x p0y p0z ... p4x p4y p4z
      t: 시뮬 시간(s), q: 관절각(도), w: 작업점(m), a: 조명축 단위벡터, p0~p4: 손바닥 점 0, 5, 9, 13, 17(m)
      R: 제어기 초기화
출력: A a1 a2 a3 a4 seen tx ty dist_mm
```

## main 제어기 갱신 시

```
cp <Embedded_System>/src/control/shadowless_control.[ch] sl_bridge/
git -C <Embedded_System> rev-parse --short HEAD > sl_bridge/FROM_MAIN_COMMIT.txt
```
