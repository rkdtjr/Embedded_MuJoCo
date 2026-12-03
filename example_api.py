"""시뮬레이션을 코드에서 쓰는 최소 예제 (화면 없음).

    python example_api.py

1) 관절 목표를 주고 움직이기  2) 헤드 카메라 이미지 받기  3) 점 조준
결과: head_camera.ppm (일반 이미지 뷰어나 GIMP로 열림)
"""
import numpy as np
import mujoco

from run_lamp import Lamp

lamp = Lamp(cad=True)          # cad=True: 실제 출력 파트 모양/무게. False: 단순 상자 모델
lamp.reset()                   # 모든 관절 0도

# 1) 관절 목표(라디안, 순서 J1 J2 J3 J4). 속도 제한(45도/초)과 범위 제한은 Lamp가 처리한다.
lamp.set_target(np.radians([30, 10, 0, -10]))
for _ in range(2 * lamp.cfg["control_hz"]):   # tick 1번 = 제어 1주기(50 Hz) = 0.02초
    lamp.tick()
print("관절 각도(도):", np.round(np.degrees(lamp.data.qpos), 2))
print("서보 토크(N·m):", np.round(lamp.data.actuator_force, 4))
print("LED 광축(월드):", np.round(lamp.axis(), 3))

# 2) 헤드 카메라 이미지: (480, 640, 3) uint8 RGB
renderer = mujoco.Renderer(lamp.model, 480, 640)
renderer.update_scene(lamp.data, camera="head_camera")
rgb = renderer.render()
with open("head_camera.ppm", "wb") as f:
    f.write(b"P6 640 480 255\n" + rgb.tobytes())
print("카메라 이미지:", rgb.shape, "-> head_camera.ppm")
renderer.close()

# 3) 책상 위 점(미터)을 LED로 겨누기. 현재 J2 높이를 유지하고 J1, J4(필요하면 J3)로 맞춘다.
target, err = lamp.aim((0.22, 0.05, 0.0))
print("조준 관절(도):", np.round(np.degrees(target), 1), "각도 오차(도):", round(err, 2))
lamp.set_target(target)
for _ in range(3 * lamp.cfg["control_hz"]):
    lamp.tick()
print("조준 후 관절(도):", np.round(np.degrees(lamp.data.qpos), 1), "접촉:", lamp.contacts() or "없음")
