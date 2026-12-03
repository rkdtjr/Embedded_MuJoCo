"""스탠드 시뮬레이션.

python run_lamp.py           뷰어 + 슬라이더 + 손 + 카메라 화면 (--cad: CAD 형상/질량, --demo: 자동 시연)
python run_lamp.py --check   모델 로드와 중립 자세 검사만(화면 없음)
python run_lamp.py --motor   관절별 왕복 시험(화면 없음)
python run_lamp.py --sweep   135개 자세 + 연속 스윕, sweep_report.csv 저장(화면 없음)
"""
import argparse
import csv
import json
import itertools
import time

import mujoco
import numpy as np

from lamp_model import HERE, analytic_j2_torque, build_xml, load_config


def cad_model(xml):
    """CAD 메시를 보여 주고 CAD 질량/관성을 쓴다. 충돌은 단순 형상으로 계산한다."""
    cad = HERE / "cad"
    info = json.loads((cad / "cad_sim.json").read_text(encoding="utf-8"))
    reach = json.loads((HERE / "config.json").read_text(encoding="utf-8"))["front_link_mm"] / 1000
    origin = {0: (0, 0, 0), 1: (0, 0, 0), 2: (0, 0, 0.28), 3: (reach, 0, 0.28), 4: (reach, 0, 0.28)}
    owner = {0: "fixed_base", 1: "yaw_body", 2: "arm_body", 3: "wrist_body", 4: "head_body"}
    color = {0: [.45, .5, .6, 1], 1: [.35, .65, .8, 1], 2: [.95, .65, .25, 1], 3: [.55, .8, .4, 1], 4: [.85, .35, .35, 1]}
    spec = mujoco.MjSpec.from_string(xml)
    for g in spec.geoms:
        if g.name not in ("desk", "workpiece") and not g.name.startswith("hand"):
            g.group = 3                      # 충돌용 단순 형상은 숨김(뷰어에서 3 키)
    assets = {}
    for name, p in info["parts"].items():
        if name == "ref_led_space":          # 설계용 빈 공간 표시. 그리면 LED 빛을 가린다
            continue
        assets[name + ".stl"] = (cad / "mesh" / f"{name}.stl").read_bytes()  # 한글 경로 대응
        spec.add_mesh(name=name, file=name + ".stl", scale=[0.001] * 3)
        spec.body(owner[p["level"]]).add_geom(
            name="cad_" + name, type=mujoco.mjtGeom.mjGEOM_MESH, meshname=name, mass=0, group=2,
            pos=[-v for v in origin[p["level"]]], contype=0, conaffinity=0,
            rgba=color[p["level"]] if p["printed"] else [.15, .15, .18, 1])
    for name, b in info["bodies"].items():
        body = spec.body(name)
        body.explicitinertial = True
        body.mass, body.ipos, body.fullinertia = b["mass"], b["com"], b["fullinertia"]
    spec.assets = assets
    return spec.compile()


class Lamp:
    def __init__(self, cfg=None, cad=False):
        self.cfg = cfg or load_config()
        self.cad = cad
        xml = build_xml(self.cfg)
        if cfg is None:
            (HERE / "lamp.xml").write_text(xml, encoding="utf-8")
        self.model = cad_model(xml) if cad else mujoco.MjModel.from_xml_string(xml)
        self.data = mujoco.MjData(self.model)
        self.scratch = mujoco.MjData(self.model)
        self.limits = np.radians(self.cfg["joint_range_deg"])
        self.target = np.zeros(self.model.nu)
        self.steps_per_ctrl = round(1 / self.cfg["control_hz"] / self.model.opt.timestep)
        self.max_step = np.radians(self.cfg["speed_limit_deg_s"]) / self.cfg["control_hz"]
        self.hand = self.model.body("hand").mocapid[0] if self.cfg["show_hand"] else -1
        mujoco.mj_forward(self.model, self.data)

    # ---- 손(사용자가 움직이는 장애물) ----
    def set_hand(self, pos, yaw=0.0):
        """손 위치(m, 손바닥 중심)와 방향(rad, Z축 회전, 0이면 손가락이 +X)."""
        self.data.mocap_pos[self.hand] = pos
        self.data.mocap_quat[self.hand] = (np.cos(yaw / 2), 0, 0, np.sin(yaw / 2))

    def get_hand(self):
        q = self.data.mocap_quat[self.hand]
        return self.data.mocap_pos[self.hand].copy(), 2 * np.arctan2(q[3], q[0])

    # ---- 헤드 카메라 ----
    def camera_image(self, width=640, height=480):
        """헤드 카메라 RGB 이미지 (height, width, 3) uint8. 현재 상태를 그린다."""
        if getattr(self, "_renderer", None) is None or self._renderer.width != width \
                or self._renderer.height != height:
            self._renderer = mujoco.Renderer(self.model, height, width)
        mujoco.mj_forward(self.model, self.data)
        self._renderer.update_scene(self.data, camera="head_camera")
        return self._renderer.render()

    @staticmethod
    def save_ppm(rgb, path):
        """추가 라이브러리 없이 이미지를 저장(PPM). 이미지 뷰어, GIMP, PIL로 열린다."""
        h, w, _ = rgb.shape
        with open(path, "wb") as f:
            f.write(f"P6 {w} {h} 255\n".encode() + rgb.tobytes())

    def set_target(self, q):
        self.target = np.clip(q, self.limits[:, 0], self.limits[:, 1])

    def reset(self, q=(0, 0, 0, 0)):
        hand = self.get_hand() if self.hand >= 0 else None
        mujoco.mj_resetData(self.model, self.data)
        if hand is not None:
            self.set_hand(*hand)
        self.data.qpos[:] = q
        self.data.ctrl[:] = q
        self.set_target(np.array(q, float))
        mujoco.mj_forward(self.model, self.data)

    def tick(self, on_step=None):
        """제어 1주기: 명령 각도를 속도 제한에 맞춰 옮기고 물리를 진행한다."""
        delta = np.clip(self.target - self.data.ctrl, -self.max_step, self.max_step)
        # 계단 명령이 만드는 인위적 토크 피크를 피하려고 물리 스텝마다 보간한다.
        for _ in range(self.steps_per_ctrl):
            self.data.ctrl[:] += delta / self.steps_per_ctrl
            mujoco.mj_step(self.model, self.data)
            if on_step:
                on_step()

    def contacts(self, data=None):
        data = data or self.data
        pairs = set()
        for i in range(data.ncon):
            c = data.contact[i]
            if c.dist <= 0:
                pairs.add("-".join(sorted((self.model.geom(int(c.geom1)).name,
                                           self.model.geom(int(c.geom2)).name))))
        return sorted(pairs)

    def axis(self, data=None):
        data = data or self.data
        return -data.site("emitter").xmat.reshape(3, 3)[:, 2]

    def cable_mm(self, q):
        """대략적 추정: 중립 450 mm + J4 여유 고리 + 관절 회전분(배선 반경 15/10 mm 가정)."""
        return (200 + self.cfg["wrist_loop_mm"] + self.cfg["front_link_mm"]
                + 15 * abs(q[1]) + 10 * abs(q[2]) + 10 * abs(q[3]))

    def aim(self, point):
        """현재 높이(J2)와 롤을 유지하고 J1, J4로 조준한다. 안 되면 롤도 훑는다.
        반환: (관절 목표, 오차 deg)."""
        point = np.asarray(point, float)
        lo, hi = self.limits[3]
        pitches = np.linspace(lo, hi, 481)
        best = self._aim_scan(point, [self.target[2]], pitches)
        if best[2] > 1:
            best = self._aim_scan(point, np.linspace(*self.limits[2], 61), pitches[::4])
        return best[1], best[2]

    def _aim_scan(self, point, rolls, pitches):
        best = None
        for q3 in rolls:
            for q4 in pitches:
                self.scratch.qpos[:] = 0, self.target[1], q3, q4
                mujoco.mj_kinematics(self.model, self.scratch)
                e, ax = self.scratch.site("emitter").xpos.copy(), self.axis(self.scratch)
                if ax[2] > -0.1:
                    continue
                hit = e + ax * (point[2] - e[2]) / ax[2]
                q1 = np.arctan2(point[1], point[0]) - np.arctan2(hit[1], hit[0])
                q1 = np.clip((q1 + np.pi) % (2 * np.pi) - np.pi, *self.limits[0])
                c, s = np.cos(-q1), np.sin(-q1)
                v = np.array([c * point[0] - s * point[1], s * point[0] + c * point[1], point[2]]) - e
                err = np.degrees(np.arccos(np.clip(ax @ v / np.linalg.norm(v), -1, 1)))
                if best is None or err < best[0]:
                    best = (err, np.array([q1, self.target[1], q3, q4]), err)
        return best or (180.0, self.target.copy(), 180.0)


def check(lamp):
    print("MuJoCo", mujoco.__version__)
    lamp.reset()
    sim, ref = float(lamp.data.qfrc_bias[1]), analytic_j2_torque(lamp.cfg)
    print("중립 헤드 위치(mm):", np.round(lamp.data.site("head_pivot").xpos * 1000, 2))
    print("중립 광축:", np.round(lamp.axis(), 4))
    note = " (해석식은 --cad 없는 단순 모델 기준이라 --cad에서는 다름)" if lamp.cad else ""
    print(f"J2 정적 토크: 시뮬레이션 {sim:.5f} / 해석식 {ref:.5f} N·m{note}")
    print("중립 접촉:", lamp.contacts() or "없음")
    lamp.data.qpos[:] = [0.2, 0.2, 0.2, 0.2]
    mujoco.mj_forward(lamp.model, lamp.data)
    print("부호 확인(+0.2 rad) 헤드(mm):", np.round(lamp.data.site("head_pivot").xpos * 1000, 1),
          "광축:", np.round(lamp.axis(), 3))


def sweep(lamp):
    rows = []
    poses = itertools.product((-90, -45, 0, 45, 90), (-30, 0, 45), (-60, 0, 60), (-60, 0, 60))
    for pose in poses:
        q = np.radians(pose)
        lamp.reset(q)
        static = lamp.contacts()
        gravity = lamp.data.qfrc_bias.copy()
        hits = set()
        for _ in range(lamp.cfg["control_hz"]):   # 1초 정착
            lamp.tick()
            hits.update(lamp.contacts())
        d = lamp.data
        err = np.degrees(d.qpos - q)
        rows.append([*pose, *np.round(np.degrees(d.qpos), 3), *np.round(err, 3),
                     *np.round(gravity, 5), *np.round(d.actuator_force, 5),
                     *np.round(d.site("head_pivot").xpos * 1000, 1), *np.round(lamp.axis(), 4),
                     round(lamp.cable_mm(d.qpos), 1), " ".join(sorted(hits | set(static)))])
        time.sleep(0.01)  # 다른 작업에 CPU 양보
    header = [f"{n}{i}" for n in ("q_target_deg_", "q_deg_", "err_deg_", "gravity_Nm_", "torque_Nm_")
              for i in (1, 2, 3, 4)]
    header += ["head_x", "head_y", "head_z", "axis_x", "axis_y", "axis_z", "cable_mm_est", "contacts"]
    out = HERE / "sweep_report.csv"
    with out.open("w", newline="", encoding="utf-8-sig") as f:
        csv.writer(f).writerows([header, *rows])

    err = np.abs([r[8:12] for r in rows]).max(axis=0)
    torque = np.abs([r[16:20] for r in rows]).max(axis=0)
    print(f"{len(rows)}개 자세, 최대 관절 오차(deg) {err}, 최대 유지 토크(N·m) {torque}")
    print("접촉이 있는 자세:", sum(bool(r[-1]) for r in rows))

    # 연속 스윕: 끝점 사이의 접촉과 토크 포화도 확인
    lamp.reset()
    hits, peak = set(), np.zeros(lamp.model.nu)
    for way in itertools.product((-90, 90), (-30, 45), (-60, 60), (-60, 60)):
        lamp.set_target(np.radians(way))
        for _ in range(6 * lamp.cfg["control_hz"]):
            lamp.tick(lambda: np.maximum(peak, np.abs(lamp.data.actuator_force), out=peak))
            hits.update(lamp.contacts())
        time.sleep(0.01)
    print("연속 스윕 접촉:", sorted(hits) or "없음")
    print("연속 스윕 최대 토크(N·m):", np.round(peak, 4), "제한:", lamp.cfg["torque_cap_Nm"])


def motor(lamp):
    """관절별로 끝에서 끝까지 움직여 토크, 추종 오차, 오버슈트를 본다."""
    hz = lamp.cfg["control_hz"]
    lamp.reset()
    print(f"중립 J2 정적 토크 {lamp.data.qfrc_bias[1]:+.4f} N·m")
    for j in range(lamp.model.nu):
        for a, b in (lamp.limits[j], lamp.limits[j][::-1]):
            q = np.zeros(lamp.model.nu)
            q[j] = a
            lamp.reset(q)
            goal = q.copy()
            goal[j] = b
            lamp.set_target(goal)
            peak = lag = over = 0.0
            saturated = False

            def record():
                nonlocal peak, lag, over, saturated
                t = abs(lamp.data.actuator_force[j])
                peak = max(peak, t)
                saturated |= bool(t >= lamp.cfg["torque_cap_Nm"][j] * 0.999)
                lag = max(lag, abs(lamp.data.ctrl[j] - lamp.data.qpos[j]))
                over = max(over, np.sign(b - a) * (lamp.data.qpos[j] - b))

            for _ in range(round(abs(b - a) / lamp.max_step) + hz):
                lamp.tick(record)
            hold = lamp.data.actuator_force[j]
            print(f"J{j+1} {np.degrees(a):+.0f}→{np.degrees(b):+.0f}°: 최대 {peak:.4f} N·m "
                  f"(제한의 {100 * peak / lamp.cfg['torque_cap_Nm'][j]:.0f}%), 유지 {hold:+.4f}, "
                  f"추종오차 {np.degrees(lag):.2f}°, 오버슈트 {np.degrees(over):.2f}°, "
                  f"포화 {'있음' if saturated else '없음'}")


def gui(lamp, demo=False, seconds=0.0):
    import tkinter as tk
    import mujoco.viewer

    log = (HERE / "run_log.csv").open("w", newline="", encoding="utf-8-sig")
    writer = csv.writer(log)
    writer.writerow(["t", "q1", "q2", "q3", "q4", "target1", "target2", "target3", "target4",
                     "tau1", "tau2", "tau3", "tau4",
                     "head_x", "head_y", "head_z", "led_x", "led_y", "led_z",
                     "cam_x", "cam_y", "cam_z", "cable_mm_est", "contacts"])
    viewer = mujoco.viewer.launch_passive(lamp.model, lamp.data,
                                          show_left_ui=False, show_right_ui=False)
    root = tk.Tk()
    root.title("스탠드 제어")
    sliders = []
    names = ("J1 좌우", "J2 상하", "J3 손목 롤", "J4 손목 피치")
    for name, (lo, hi) in zip(names, lamp.cfg["joint_range_deg"]):
        s = tk.Scale(root, label=name + " (deg)", from_=lo, to=hi, resolution=0.5,
                     orient="horizontal", length=340)
        s.pack()
        sliders.append(s)
    note = tk.StringVar()
    status = tk.StringVar()

    def show(q):
        for s, v in zip(sliders, np.degrees(q)):
            s.set(round(float(v), 1))

    def reset():
        with viewer.lock():
            lamp.reset()
        show(np.zeros(4))

    def aim():
        x, y = np.array(lamp.cfg["workpiece_xy_mm"]) / 1000
        q, err = lamp.aim((x, y, 0.02))
        show(q)
        note.set(f"작업물 조준 각도 오차 {err:.2f}°" + (" (도달 불가)" if err > 1 else ""))

    def toggle_camera():
        with viewer.lock():
            if viewer.cam.type == mujoco.mjtCamera.mjCAMERA_FIXED:
                viewer.cam.type = mujoco.mjtCamera.mjCAMERA_FREE
            else:
                viewer.cam.type = mujoco.mjtCamera.mjCAMERA_FIXED
                viewer.cam.fixedcamid = lamp.model.camera("head_camera").id

    # 손: 슬라이더로 옮기거나, 뷰어에서 손을 더블클릭해 선택한 뒤 Ctrl + 오른쪽 드래그
    hand_sl, hand_last = [], [None]
    if lamp.hand >= 0:
        hf = tk.LabelFrame(root, text="손 (뷰어: 손 더블클릭 → Ctrl+오른쪽 드래그)")
        hf.pack(padx=4, pady=4)
        (px, py, pz), yaw = lamp.get_hand()
        for text, lo, hi, v in (("X 앞뒤 mm", 0, 400, px * 1000), ("Y 좌우 mm", -250, 250, py * 1000),
                                ("Z 높이 mm", 15, 300, pz * 1000), ("회전 deg", -180, 180, np.degrees(yaw))):
            s = tk.Scale(hf, label=text, from_=lo, to=hi, resolution=1, orient="horizontal", length=320)
            s.set(round(v))
            s.pack()
            hand_sl.append(s)

    def hand_sync():
        """슬라이더가 바뀌면 손을 옮기고, 뷰어에서 끌어 옮겼으면 슬라이더를 따라가게 한다."""
        if not hand_sl:
            return
        vals = [s.get() for s in hand_sl]
        if vals != hand_last[0]:
            lamp.set_hand(np.array(vals[:3]) / 1000, np.radians(vals[3]))
        else:
            (px, py, pz), yaw = lamp.get_hand()
            now = [round(px * 1000), round(py * 1000), round(pz * 1000), round(np.degrees(yaw))]
            if now != vals:
                for s, v in zip(hand_sl, now):
                    s.set(v)
                vals = [s.get() for s in hand_sl]
        hand_last[0] = vals

    cam_label = tk.Label(root, text="헤드 카메라")
    cam_label.pack()
    cam_img = [None]
    from fake_perception import FakePerception
    percep = FakePerception(lamp)
    overlay_on = tk.BooleanVar(value=True)
    tk.Checkbutton(root, text="인식 결과 표시 (가짜 MediaPipe 손 21점 / YOLO 사각형)", variable=overlay_on).pack()
    yolo_mode = tk.StringVar(value="always")
    ymf = tk.Frame(root)
    ymf.pack()
    tk.Label(ymf, text="YOLO 검출:").pack(side="left")
    for text, val in (("무조건(가려져도)", "always"), (f"{int(percep.min_visible * 100)}% 이상 보여야", "visible")):
        tk.Radiobutton(ymf, text=text, value=val, variable=yolo_mode).pack(side="left")

    demo_on = tk.BooleanVar(value=demo)
    tk.Checkbutton(root, text="자동 시연", variable=demo_on).pack()
    poses = [(0, 0, 0, 0), (60, 0, 0, 0), (-60, 0, 0, 0), (0, 40, 0, -40), (0, -25, 0, 25),
             (0, 0, 60, 0), (0, 0, -60, 0), (0, 0, 0, 50), (0, 0, 0, -50), (45, 20, 30, -20),
             (-45, -20, -30, 20)]

    bar = tk.Frame(root)
    bar.pack()
    for text, fn in (("홈", lambda: show(np.zeros(4))), ("리셋", reset),
                     ("작업물 조준", aim), ("카메라 전환", toggle_camera)):
        tk.Button(bar, text=text, command=fn).pack(side="left", padx=3, pady=3)
    tk.Label(root, textvariable=note).pack()
    tk.Label(root, textvariable=status, justify="left", font=("Consolas", 10)).pack()

    period = 1 / lamp.cfg["control_hz"]
    state = {"n": 0, "next": time.perf_counter()}

    def loop():
        if not viewer.is_running() or (seconds and time.perf_counter() - t0 > seconds):
            root.destroy()
            return
        if demo_on.get():
            show(np.radians(poses[int(lamp.data.time / 3) % len(poses)]))
        with viewer.lock():
            hand_sync()
            lamp.set_target(np.radians([s.get() for s in sliders]))
            lamp.tick()
        state["n"] += 1
        if state["n"] % 2 == 0:
            viewer.sync()
        if state["n"] % 5 == 0:
            with viewer.lock():
                rgb = lamp.camera_image(320, 240)
                percep.object_mode = yolo_mode.get()
                if overlay_on.get():
                    rgb = percep.draw(rgb)
            cam_img[0] = tk.PhotoImage(data=b"P6 320 240 255\n" + rgb.tobytes(), format="PPM")
            cam_label.configure(image=cam_img[0])
            d = lamp.data
            hits = lamp.contacts()
            head = d.site("head_pivot").xpos * 1000
            ax = lamp.axis()
            cam_ax = -d.site("camera_site").xmat.reshape(3, 3)[:, 2]
            cable = lamp.cable_mm(d.qpos)
            writer.writerow([round(d.time, 3), *d.qpos, *d.ctrl, *d.actuator_force,
                             *head, *ax, *cam_ax, round(cable, 1), " ".join(hits)])
            status.set(f"헤드 mm : {np.round(head, 1)}\n광축    : {np.round(ax, 3)}\n"
                       f"토크 N·m: {np.round(d.actuator_force, 3)}\n"
                       f"케이블  : 약 {cable:.0f} / 500 mm (추정)\n"
                       f"접촉    : {', '.join(hits) or '없음'}")
        state["next"] = max(state["next"] + period, time.perf_counter() - 0.1)
        root.after(max(1, int((state["next"] - time.perf_counter()) * 1000)), loop)

    t0 = time.perf_counter()
    loop()
    try:
        root.mainloop()
    finally:
        if getattr(lamp, "_renderer", None) is not None:   # 창보다 먼저 정리(GLFW 경고 방지)
            lamp._renderer.close()
            lamp._renderer = None
        viewer.close()
        log.close()


if __name__ == "__main__":
    p = argparse.ArgumentParser()
    p.add_argument("--check", action="store_true")
    p.add_argument("--motor", action="store_true")
    p.add_argument("--sweep", action="store_true")
    p.add_argument("--cad", action="store_true")
    p.add_argument("--demo", action="store_true")
    p.add_argument("--seconds", type=float, default=0, help="창 모드를 이 시간 뒤 자동 종료(시험용)")
    a = p.parse_args()
    lamp = Lamp(cad=a.cad)
    if a.check:
        check(lamp)
    if a.motor:
        motor(lamp)
    if a.sweep:
        sweep(lamp)
    if not (a.check or a.motor or a.sweep):
        gui(lamp, a.demo, a.seconds)
