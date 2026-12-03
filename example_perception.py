"""가짜 인식 예제 (화면 없음).

    python example_perception.py

손이 작업대 쪽으로 들어온 상황에서 가짜 MediaPipe(손 21점)와 가짜 YOLO(물체 사각형)의 출력을 보여 주고,
인식 결과를 그린 카메라 이미지를 저장한다. 결과: perception.ppm
그림자를 어떻게 측정하고 어떤 자세를 고를지는 팀이 정한다(AGENTS.md의 "팀원 안내" 참고).
"""
import numpy as np

from run_lamp import Lamp
from fake_perception import FakePerception, LANDMARK_NAMES

lamp = Lamp(cad=True)
lamp.reset()
fp = FakePerception(lamp, noise_px=1.0, drop_prob=0.0, seed=0)   # 1픽셀 노이즈, 인식 실패 없음

lamp.set_hand((0.30, 0.0, 0.06), yaw=np.radians(180))            # 손가락이 작업대 위로
hands, objects = fp.hands(), fp.objects()

if hands:
    h = hands[0]
    print(f"손 인식: {h['handedness']} {h['score']:.2f}, 화면 안 {h['in_frame'].sum()}/21점, "
          f"가려지지 않음 {h['visible'].sum()}/21점")
    for k in (0, 4, 8, 12):
        x, y, z = h["landmarks"][k]
        print(f"  {LANDMARK_NAMES[k]:<18} x={x:.3f} y={y:.3f} z={z:+.3f}   (월드 m: {np.round(h['world'][k], 3)})")
else:
    print("손 인식 안 됨(화면 밖이거나 인식 실패)")

for o in objects:
    print(f"물체 인식: {o['cls']} {o['conf']:.2f} xyxy={np.round(o['xyxy']).astype(int).tolist()} "
          f"보이는 비율 {o['visible_ratio']:.2f} (월드 m: {np.round(o['world'], 3)})")

# 시뮬이 아는 정답 값: 알고리즘에서 그림자/가림을 계산할 때 재료로 쓸 수 있다
print("LED 위치(m):", np.round(lamp.data.site("emitter").xpos, 3), "광축:", np.round(lamp.axis(), 3))
print("LED 빛 퍼짐(반각, 도):", lamp.cfg["led_half_angle_deg"])

lamp.save_ppm(fp.draw(lamp.camera_image(), hands, objects), "perception.ppm")
print("인식 결과 이미지 -> perception.ppm")
