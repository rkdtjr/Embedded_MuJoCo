"""시뮬레이션을 코드에서 쓰는 최소 예제 (화면 없음).

    python example_api.py

1) 관절 움직이기  2) 손 옮기기  3) 헤드 카메라 이미지 저장  4) 점 조준
결과: camera_no_hand.ppm, camera_with_hand.ppm (이미지 뷰어, GIMP, PIL로 열림)
"""
import numpy as np

from run_lamp import Lamp

lamp = Lamp(cad=True)          # cad=True: 실제 출력 파트 모양/무게. False: 단순 상자 모델
lamp.reset()                   # 모든 관절 0도 (손 위치는 유지)

# 1) 관절 목표(라디안, 순서 J1 J2 J3 J4). 속도 제한(45도/초)과 범위 제한은 Lamp가 처리한다.
lamp.set_target(np.radians([20, 10, 0, -10]))
for _ in range(2 * lamp.cfg["control_hz"]):   # tick 1번 = 제어 1주기(50 Hz) = 0.02초
    lamp.tick()
print("관절 각도(도):", np.round(np.degrees(lamp.data.qpos), 2))
print("서보 토크(N·m):", np.round(lamp.data.actuator_force, 4))
print("LED 광축(월드):", np.round(lamp.axis(), 3))

# 2) 손: 위치(m, 손바닥 중심), 방향(rad, Z축 회전, 0이면 손가락이 +X). 물리 영향 없이 바로 옮겨진다.
lamp.set_hand((0.6, 0.6, 0.02))                      # 화면 밖으로 치우기
lamp.save_ppm(lamp.camera_image(), "camera_no_hand.ppm")
lamp.set_hand((0.22, 0.04, 0.10), yaw=np.radians(-30))
pos, yaw = lamp.get_hand()
print("손 위치(m):", np.round(pos, 3), "방향(도):", round(float(np.degrees(yaw)), 1))

# 3) 헤드 카메라 이미지: (480, 640, 3) uint8 RGB
rgb = lamp.camera_image()                            # camera_image(320, 240)처럼 크기 지정 가능
lamp.save_ppm(rgb, "camera_with_hand.ppm")
print("카메라 이미지:", rgb.shape, "-> camera_with_hand.ppm")

# 4) 책상 위 점(미터)을 LED로 겨누기. 현재 J2 높이를 유지하고 J1, J4(필요하면 J3)로 맞춘다.
target, err = lamp.aim((0.22, 0.05, 0.0))
print("조준 관절(도):", np.round(np.degrees(target), 1), "각도 오차(도):", round(err, 2))
lamp.set_target(target)
for _ in range(3 * lamp.cfg["control_hz"]):
    lamp.tick()
print("조준 후 관절(도):", np.round(np.degrees(lamp.data.qpos), 1), "접촉:", lamp.contacts() or "없음")
