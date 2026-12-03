"""가짜 인식기: 시뮬레이션의 정답 위치를 MediaPipe / YOLO 출력과 같은 형식으로 만든다.

실물에서는 카메라 영상 -> MediaPipe(손 21점) / YOLO(물체 사각형)를 쓰지만, 하드웨어가 없는 동안은
이 모듈로 "인식이 됐다고 치고" 위치 결정 알고리즘을 개발한다. 출력 형식을 실물과 맞춰 두었으므로
나중에 진짜 인식기로 바꿔도 알고리즘 코드는 그대로 쓸 수 있다.

    from run_lamp import Lamp
    from fake_perception import FakePerception
    lamp = Lamp(cad=True)
    fp = FakePerception(lamp)                # noise_px, drop_prob로 현실감 조절
    hands = fp.hands()                       # MediaPipe 형식
    objects = fp.objects()                   # YOLO 형식

좌표 규칙
- 픽셀: (u, v), 왼쪽 위가 (0, 0), u는 오른쪽, v는 아래.
- 정규화 좌표: MediaPipe처럼 x = u / width, y = v / height (0~1, 화면 밖이면 범위를 벗어남).
- MediaPipe z: 손목 기준 상대 깊이. 카메라에 가까울수록 음수. x와 비슷한 크기로 맞춘 근사값.
"""
import numpy as np
import mujoco

# ---- 손 관절 21점: MediaPipe 번호 순서, 손 바디 좌표(mm). yaw 0이면 손가락이 +X, 손바닥이 아래(-Z). ----
# 시뮬 손(lamp_model.py)은 오른손 모양: 엄지가 +Y 쪽.
_FINGERS = {          # 이름: (y, 길이) - lamp_model.py의 손가락 캡슐과 같은 값
    "index": (27, 52), "middle": (9, 66), "ring": (-9, 70), "pinky": (-27, 58)}


def _hand_points_mm():
    pts = [(-40, 0, 2)]                                       # 0 WRIST
    a, b = np.array([10, 38, -2.0]), np.array([40, 62, -6.0])  # 엄지 캡슐
    pts += [(0, 25, -2), tuple(a), tuple(a + 0.55 * (b - a)), tuple(b + 9 * (b - a) / np.linalg.norm(b - a))]
    for y, n in _FINGERS.values():                            # MCP, PIP, DIP, TIP
        s, e = np.array([40, y, 0.0]), np.array([40 + n, y, -4.0])
        d = (e - s) / np.linalg.norm(e - s)
        pts += [tuple(s), tuple(s + 0.45 * (e - s)), tuple(s + 0.75 * (e - s)), tuple(e + 8 * d)]
    return np.array(pts) / 1000.0


HAND_POINTS = _hand_points_mm()          # (21, 3) m
LANDMARK_NAMES = ["WRIST", "THUMB_CMC", "THUMB_MCP", "THUMB_IP", "THUMB_TIP",
                  "INDEX_FINGER_MCP", "INDEX_FINGER_PIP", "INDEX_FINGER_DIP", "INDEX_FINGER_TIP",
                  "MIDDLE_FINGER_MCP", "MIDDLE_FINGER_PIP", "MIDDLE_FINGER_DIP", "MIDDLE_FINGER_TIP",
                  "RING_FINGER_MCP", "RING_FINGER_PIP", "RING_FINGER_DIP", "RING_FINGER_TIP",
                  "PINKY_MCP", "PINKY_PIP", "PINKY_DIP", "PINKY_TIP"]
HAND_CONNECTIONS = [(0, 1), (1, 2), (2, 3), (3, 4), (0, 5), (5, 6), (6, 7), (7, 8), (5, 9), (9, 10),
                    (10, 11), (11, 12), (9, 13), (13, 14), (14, 15), (15, 16), (13, 17), (0, 17),
                    (17, 18), (18, 19), (19, 20)]


class FakePerception:
    def __init__(self, lamp, width=640, height=480, noise_px=0.0, drop_prob=0.0,
                 object_geoms=("workpiece",), object_class="object", object_mode="always",
                 min_visible=0.3, seed=None):
        """noise_px: 좌표 흔들림(픽셀 표준편차). drop_prob: 프레임마다 인식에 실패할 확률.
        object_mode: "always" = 일부라도 화면 안이면 검출(가려져도),
                     "visible" = 보이는 비율이 min_visible 이상일 때만 검출."""
        if object_mode not in ("always", "visible"):
            raise ValueError('object_mode는 "always" 또는 "visible"')
        self.object_mode, self.min_visible = object_mode, min_visible
        self.lamp, self.w, self.h = lamp, width, height
        self.noise_px, self.drop_prob = noise_px, drop_prob
        self.object_geoms, self.object_class = object_geoms, object_class
        self.rng = np.random.default_rng(seed)
        m = lamp.model
        self.cam = m.camera("head_camera").id
        fovy = np.radians(m.cam_fovy[self.cam])
        self.f = (height / 2) / np.tan(fovy / 2)             # 정사각 픽셀
        self.hand_geoms = {m.geom(i).id for i in range(m.ngeom) if m.geom(i).name.startswith("hand")}
        self.cam_body = int(m.cam_bodyid[self.cam])            # 카메라가 달린 헤드: 광선이 자기 자신에 맞지 않게 제외

    # ---- 카메라 ----
    def project(self, pts):
        """월드 좌표(N, 3, m) -> 픽셀 (N, 2), 깊이 (N,). 깊이 <= 0이면 카메라 뒤."""
        d = self.lamp.data
        c, R = d.cam_xpos[self.cam], d.cam_xmat[self.cam].reshape(3, 3)
        loc = (np.atleast_2d(pts) - c) @ R                    # 카메라 좌표(x 오른쪽, y 위, -z 앞)
        depth = -loc[:, 2]
        safe = np.where(depth > 1e-6, depth, np.nan)
        u = self.w / 2 + self.f * loc[:, 0] / safe
        v = self.h / 2 - self.f * loc[:, 1] / safe
        return np.stack([u, v], 1), depth

    def _visible(self, pts, allowed):
        """카메라에서 각 점까지 다른 물체에 가리지 않는지(광선 검사)."""
        m, d = self.lamp.model, self.lamp.data
        c = d.cam_xpos[self.cam].copy()
        out, gid = [], np.array([-1], dtype=np.int32)
        for p in pts:
            vec = p - c
            dist = mujoco.mj_ray(m, d, c, vec, None, 1, self.cam_body, gid)
            out.append(dist < 0 or dist > 0.98 or int(gid[0]) in allowed)
        return np.array(out)

    # ---- 가짜 MediaPipe ----
    def hand_world_points(self):
        """손 관절 21점의 월드 좌표(m). 손이 없으면 None."""
        lamp = self.lamp
        if lamp.hand < 0:
            return None
        pos = lamp.data.mocap_pos[lamp.hand]
        R = np.zeros(9)
        mujoco.mju_quat2Mat(R, lamp.data.mocap_quat[lamp.hand])
        return pos + HAND_POINTS @ R.reshape(3, 3).T

    def hands(self):
        """MediaPipe Hands 형식 목록. 손이 화면에 없거나 인식 실패면 빈 목록.
        각 항목: landmarks (21, 3) 정규화 [x, y, z], pixels (21, 2), visible (21,) bool,
                 in_frame (21,) bool, handedness ("Right"), score."""
        mujoco.mj_forward(self.lamp.model, self.lamp.data)   # 방금 옮긴 손/관절 위치를 반영
        world = self.hand_world_points()
        if world is None or self.rng.random() < self.drop_prob:
            return []
        px, depth = self.project(world)
        in_frame = (depth > 0) & (px[:, 0] >= 0) & (px[:, 0] < self.w) & (px[:, 1] >= 0) & (px[:, 1] < self.h)
        if in_frame.sum() < 5:                                 # 손 대부분이 화면 밖이면 인식 안 된 것으로
            return []
        if self.noise_px:
            px = px + self.rng.normal(0, self.noise_px, px.shape)
        z = (depth - depth[0]) * self.f / depth[0] / self.w
        lm = np.column_stack([px[:, 0] / self.w, px[:, 1] / self.h, z])
        return [{"landmarks": lm, "pixels": px, "in_frame": in_frame,
                 "visible": in_frame & self._visible(world, self.hand_geoms),
                 "handedness": "Right", "score": 0.95, "world": world}]

    # ---- 가짜 YOLO ----
    def objects(self):
        """YOLO 형식 목록: {"cls", "conf", "xyxy"(픽셀), "xyxyn"(정규화), "visible_ratio", "world"}.
        visible_ratio: 물체 윗면 5x5 점 중 화면 안에 있고 다른 물체에 가리지 않은 비율.
        object_mode에 따라 가려진 물체를 내보낼지 정한다(__init__ 참고)."""
        m, d = self.lamp.model, self.lamp.data
        mujoco.mj_forward(m, d)                               # 방금 옮긴 손/관절 위치를 반영
        out = []
        for name in self.object_geoms:
            g = m.geom(name).id
            corners = np.array([[sx, sy, sz] for sx in (-1, 1) for sy in (-1, 1) for sz in (-1, 1)])
            world = d.geom_xpos[g] + (corners * m.geom_size[g]) @ d.geom_xmat[g].reshape(3, 3).T
            px, depth = self.project(world)
            if (depth <= 0).any() or self.rng.random() < self.drop_prob:
                continue
            x1, y1 = px.min(0)
            x2, y2 = px.max(0)
            box = np.array([max(x1, 0), max(y1, 0), min(x2, self.w - 1), min(y2, self.h - 1)])
            if box[2] <= box[0] or box[3] <= box[1]:
                continue                                       # 화면 밖
            if self.noise_px:
                box = box + self.rng.normal(0, self.noise_px, 4)
            top = d.geom_xpos[g] + np.array([0, 0, m.geom_size[g][2] + 1e-3])
            samples = top + np.array([[a, b, 0] for a in np.linspace(-1, 1, 5) for b in np.linspace(-1, 1, 5)]) \
                * np.array([m.geom_size[g][0] * 0.9, m.geom_size[g][1] * 0.9, 0])
            spx, sdepth = self.project(samples)
            framed = (sdepth > 0) & (spx[:, 0] >= 0) & (spx[:, 0] < self.w) & (spx[:, 1] >= 0) & (spx[:, 1] < self.h)
            vis = float((framed & self._visible(samples, {g})).mean())   # 화면 안이면서 안 가린 비율
            if self.object_mode == "visible" and vis < self.min_visible:
                continue
            out.append({"cls": self.object_class, "conf": 0.9, "xyxy": box,
                        "xyxyn": box / np.array([self.w, self.h, self.w, self.h]),
                        "visible_ratio": vis, "world": d.geom_xpos[g].copy()})
        return out

    # ---- 화면 표시 ----
    def draw(self, rgb, hands=None, objects=None):
        """카메라 이미지(rgb)에 인식 결과를 그린 복사본. 이미지 크기가 달라도 비율로 맞춘다."""
        img = rgb.copy()
        sx, sy = img.shape[1] / self.w, img.shape[0] / self.h
        hands = self.hands() if hands is None else hands
        objects = self.objects() if objects is None else objects
        for o in objects:
            x1, y1, x2, y2 = o["xyxy"] * [sx, sy, sx, sy]
            for a, b in (((x1, y1), (x2, y1)), ((x2, y1), (x2, y2)), ((x2, y2), (x1, y2)), ((x1, y2), (x1, y1))):
                _line(img, a, b, (40, 120, 255))
        for h in hands:
            p = h["pixels"] * [sx, sy]
            for i, j in HAND_CONNECTIONS:
                _line(img, p[i], p[j], (255, 255, 255))
            for k, q in enumerate(p):
                _dot(img, q, (0, 220, 0) if h["visible"][k] else (220, 0, 0))
        return img


def _dot(img, p, color, r=2):
    if not np.all(np.isfinite(p)):
        return
    x, y = int(round(p[0])), int(round(p[1]))
    img[max(y - r, 0):max(y + r + 1, 0), max(x - r, 0):max(x + r + 1, 0)] = color


def _line(img, a, b, color):
    if not (np.all(np.isfinite(a)) and np.all(np.isfinite(b))):
        return
    n = int(max(abs(b[0] - a[0]), abs(b[1] - a[1]), 1))
    xs = np.linspace(a[0], b[0], n + 1).round().astype(int)
    ys = np.linspace(a[1], b[1], n + 1).round().astype(int)
    ok = (xs >= 0) & (xs < img.shape[1]) & (ys >= 0) & (ys < img.shape[0])
    img[ys[ok], xs[ok]] = color
