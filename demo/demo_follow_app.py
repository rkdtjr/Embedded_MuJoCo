"""손 슬라이더로 시뮬 손을 옮기면 main 제어기(sl_bridge/sim_bridge)가 램프를 움직인다.
관절 슬라이더는 제어기가 낸 각도를 보여 준다. 헤드 카메라 화면에는 MediaPipe 21점만 그린다(YOLO 사각형 없음).
원본 run_lamp.py는 고치지 않는다.

  python demo/demo_follow_app.py [--cad]   (저장소 맨 위에서, sl_bridge를 먼저 빌드)
"""
import os
import subprocess
import sys
import tkinter

import numpy as np

import demo_app                       # tkinter 패치(위치 기록), 뷰어 시작 시점
import fake_perception
import run_lamp

BRIDGE = demo_app.HERE.parent / "sl_bridge" / ("sim_bridge.exe" if os.name == "nt" else "sim_bridge")
PALM = (0, 5, 9, 13, 17)

# ---- 화면: MediaPipe만 ----
fake_perception.FakePerception.objects = lambda self: []          # YOLO 사각형 없음
_Check, _Radio, _Label = tkinter.Checkbutton, tkinter.Radiobutton, tkinter.Label


class Check(_Check):
    def __init__(self, master=None, **k):
        if "YOLO" in str(k.get("text", "")):
            k["text"] = "인식 결과 표시 (MediaPipe 손 21점)"
        self._hide = "자동 시연" in str(k.get("text", ""))
        super().__init__(master, **k)

    def pack(self, *a, **k):
        if not self._hide:
            super().pack(*a, **k)


class Radio(_Radio):                   # YOLO 검출 방식 선택은 숨김
    def pack(self, *a, **k):
        pass


class Label(_Label):
    def __init__(self, master=None, **k):
        self._hide = "YOLO" in str(k.get("text", ""))
        super().__init__(master, **k)

    def pack(self, *a, **k):
        if not self._hide:
            super().pack(*a, **k)


tkinter.Checkbutton, tkinter.Radiobutton, tkinter.Label = Check, Radio, Label


class FollowLamp(run_lamp.Lamp):
    def __init__(self, cad):
        super().__init__(cfg=run_lamp.load_config(), cad=cad)
        self.fp = fake_perception.FakePerception(self)
        # 시작할 때 손을 헤드 카메라 바로 아래(작업점이 책상 위 약 (240, 0) mm)에 둔다
        pos, yaw = self.get_hand()
        pos[2] = 0.035
        self.set_hand(pos, yaw)
        p = self.fp.hand_world_points()
        work = (p[4] + p[8]) / 2
        pos[:2] += np.array([0.24, 0.0]) - work[:2]
        self.set_hand(pos, yaw)
        self.bridge = subprocess.Popen([str(BRIDGE)], stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                                       text=True, bufsize=1)

    def _control(self):
        q = np.degrees(self.data.qpos[:4])
        p = self.fp.hand_world_points()
        nums = [float(self.data.time), *q]
        if p is None:
            line = "S " + " ".join(f"{v:.6f}" for v in nums) + " 0"
        else:
            across, thumb = p[5] - p[17], p[2] - p[17]
            span = across / np.linalg.norm(across) + thumb / np.linalg.norm(thumb)
            rest = [*((p[4] + p[8]) / 2), *span, *p[list(PALM)].ravel()]
            line = "S " + " ".join(f"{v:.6f}" for v in nums) + " 1 " + " ".join(f"{v:.6f}" for v in rest)
        self.bridge.stdin.write(line + "\n")
        self.bridge.stdin.flush()
        ans = self.bridge.stdout.readline().split()
        if len(ans) == 9 and ans[0] == "A":
            deg = [float(v) for v in ans[1:5]]
            self.set_target(np.radians(deg))
            for s, v in zip(demo_app.SCALES[:4], deg):     # 관절 슬라이더에 제어기 각도 표시
                s.set(round(v * 2) / 2)

    def tick(self, on_step=None):
        self._control()
        return super().tick(on_step)

    def close(self):
        self.bridge.stdin.close()
        self.bridge.wait(timeout=2)


if __name__ == "__main__":
    lamp = FollowLamp(cad="--cad" in sys.argv)
    try:
        run_lamp.gui(lamp, demo=False)
    finally:
        lamp.close()
