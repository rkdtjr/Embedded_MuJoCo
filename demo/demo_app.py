"""데모용: run_lamp.py 창을 그대로 띄우고 뷰어 시점을 램프와 손이 크게 보이게 맞춘다.
슬라이더와 버튼 위치를 demo/widgets.json에 적는다(녹화 자동화용, git에는 올리지 않음).
원본 run_lamp.py는 고치지 않는다.

  python demo/demo_app.py [--cad]        (저장소 맨 위에서)
"""
import json
import sys
import tkinter
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent))
import run_lamp  # noqa: E402

SCALES, BUTTONS = [], []


class RecScale(tkinter.Scale):
    def __init__(self, *a, **k):
        super().__init__(*a, **k)
        SCALES.append(self)


class RecButton(tkinter.Button):
    def __init__(self, *a, **k):
        super().__init__(*a, **k)
        BUTTONS.append(self)


class RecTk(tkinter.Tk):
    def __init__(self, *a, **k):
        super().__init__(*a, **k)
        self.after(2500, self.dump)

    def dump(self):
        out = {"root": self.winfo_id(), "root_frame": int(self.wm_frame(), 16), "scales": [], "buttons": []}
        for s in SCALES:
            lo, hi = float(s.cget("from")), float(s.cget("to"))
            out["scales"].append({
                "label": s.cget("label"), "from": lo, "to": hi, "hwnd": s.winfo_id(),
                "w": s.winfo_width(), "h": s.winfo_height(),
                "p_from": list(s.coords(lo)), "p_to": list(s.coords(hi)), "value": float(s.get())})
        for b in BUTTONS:
            out["buttons"].append({"text": b.cget("text"), "hwnd": b.winfo_id(),
                                   "w": b.winfo_width(), "h": b.winfo_height()})
        (HERE / "widgets.json").write_text(json.dumps(out, ensure_ascii=False, indent=1), encoding="utf-8")
        self.after(1000, self.dump)       # 창을 옮겨도 최신 값 유지


tkinter.Scale, tkinter.Button, tkinter.Tk = RecScale, RecButton, RecTk

import mujoco.viewer  # noqa: E402
_launch = mujoco.viewer.launch_passive
CAM = dict(lookat=(0.14, 0.0, 0.13), distance=1.05, azimuth=145.0, elevation=-24.0)


def launch_passive(*a, **k):
    """뷰어 시작 시점을 램프와 손이 크게 보이게 맞춘다."""
    v = _launch(*a, **k)
    with v.lock():
        v.cam.lookat[:] = CAM["lookat"]
        v.cam.distance, v.cam.azimuth, v.cam.elevation = CAM["distance"], CAM["azimuth"], CAM["elevation"]
    return v


mujoco.viewer.launch_passive = launch_passive

if __name__ == "__main__":
    lamp = run_lamp.Lamp(cfg=run_lamp.load_config(), cad="--cad" in sys.argv)
    run_lamp.gui(lamp, demo=False)
