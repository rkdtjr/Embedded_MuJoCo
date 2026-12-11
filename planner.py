"""손 그림자를 피하는 스탠드 자세 결정 (v0).

입력은 실물에서도 얻을 수 있는 값만 쓴다.
  - hands: MediaPipe Hands 형식 손 인식 결과 (fake_perception.FakePerception.hands()와 같은 형식)
  - q: 현재 관절 각도 4개(rad). 실물에서는 마지막으로 보낸 서보 명령 각도.
출력: 관절 목표 4개(rad).

작업물 검출(YOLO)은 쓰지 않는다. 사람은 손가락 끝 바로 앞에서 작업하므로
"검지/중지 끝에서 손가락 방향으로 work_ahead 만큼 앞의 책상 면"을 작업 지점으로 본다.

방법
  1. 손 21점(화면 좌표 + 상대 깊이)과 손바닥 길이 가정으로 손의 3D 위치를 추정한다.
  2. 손을 캡슐(손가락 마디, 손바닥, 팔뚝) 묶음으로 근사한다.
  3. J1, J2 격자 후보마다 J3, J4로 작업 지점을 조준하고,
     LED -> 작업 지점 주변 점들로 가는 빛이 손 캡슐에 막히는 비율(그림자 추정)을 센다.
  4. 비용 = 그림자 + 이동 시간 + 조준 오차 + 비스듬한 빛 + 손과 너무 가까움 + 손이 화면 밖.
  5. 지금 자세의 그림자가 적으면 움직이지 않는다. 더 나은 자세가 confirm번 연속으로 나와야 옮긴다.

이 모듈은 시뮬의 정답 위치(world)를 쓰지 않는다. 기구학 계산에만 MuJoCo 모델을 쓴다.
"""
from dataclasses import dataclass

import mujoco
import numpy as np

# MediaPipe 손 연결(뼈)
HAND_CONNECTIONS = [(0, 1), (1, 2), (2, 3), (3, 4), (0, 5), (5, 6), (6, 7), (7, 8), (5, 9), (9, 10),
                    (10, 11), (11, 12), (9, 13), (13, 14), (14, 15), (15, 16), (13, 17), (0, 17),
                    (17, 18), (18, 19), (19, 20)]
PALM_EDGES = [(0, 5), (0, 9), (0, 13), (0, 17), (5, 17)]

# 손 크기 가정(m): 손목 -> 손가락 뿌리(MCP). 성인 평균 근처 값. 실제 사용자 손으로 보정하면 깊이 추정이 좋아진다.
PALM_BONES = {(0, 5): 0.085, (0, 9): 0.085, (0, 17): 0.080}


@dataclass
class HandEstimate:
    points: np.ndarray      # (21, 3) 추정 월드 좌표(m)
    direction: np.ndarray   # 손목 -> 손가락 수평 단위벡터
    work: np.ndarray        # 작업 지점(책상 면, m)
    capsules: tuple         # (A (C,3), B (C,3), r (C,))


@dataclass
class Candidate:
    q: np.ndarray
    cost: float
    shadow: float           # 작업 지점 주변 점 중 손에 막힌 비율(추정)
    aim_err_deg: float
    move_s: float
    detail: dict


def _seg_dist(p0, p1, q0, q1):
    """선분 p0-p1 과 q0-q1 사이 최단 거리. 모든 인자는 (..., 3)로 브로드캐스트."""
    d1, d2, r = p1 - p0, q1 - q0, p0 - q0
    a = np.maximum((d1 * d1).sum(-1), 1e-12)
    e = np.maximum((d2 * d2).sum(-1), 1e-12)
    b, c, f = (d1 * d2).sum(-1), (d1 * r).sum(-1), (d2 * r).sum(-1)
    denom = a * e - b * b
    s = np.where(denom > 1e-12, np.clip((b * f - c * e) / np.maximum(denom, 1e-12), 0, 1), 0.0)
    t = (b * s + f) / e
    s = np.where(t < 0, np.clip(-c / a, 0, 1), np.where(t > 1, np.clip((b - c) / a, 0, 1), s))
    t = np.clip(t, 0, 1)
    return np.linalg.norm(p0 + d1 * s[..., None] - (q0 + d2 * t[..., None]), axis=-1)


class ShadowPlanner:
    def __init__(self, model, cfg, width=640, height=480, work_ahead=0.02, work_radius=0.025,
                 j1_step_deg=15.0, j2_step_deg=15.0, shadow_ok=0.10, margin=0.3, confirm=3,
                 min_clearance=0.05):
        self.m, self.cfg = model, cfg
        self.d = mujoco.MjData(model)
        self.w, self.h = width, height
        self.cam = model.camera("head_camera").id
        self.f = (height / 2) / np.tan(np.radians(model.cam_fovy[self.cam]) / 2)
        self.lim = np.radians(cfg["joint_range_deg"])
        self.speed = np.radians(cfg["speed_limit_deg_s"])
        self.half_angle = np.radians(cfg["led_half_angle_deg"])
        self.work_ahead, self.work_radius = work_ahead, work_radius
        self.shadow_ok, self.margin, self.confirm = shadow_ok, margin, confirm
        self.min_clearance = min_clearance
        self.arm = model.body("arm_body").id
        self.emitter = model.site("emitter").id
        self.pivot = model.site("head_pivot").id
        self.grid = [(a, b)
                     for a in np.arange(self.lim[0, 0], self.lim[0, 1] + 1e-9, np.radians(j1_step_deg))
                     for b in np.arange(self.lim[1, 0], self.lim[1, 1] + 1e-9, np.radians(j2_step_deg))]
        # 작업 지점 주변 표본점(책상 면 위 원판: 가운데 1 + 6 + 6)
        ring = [(0.0, 0.0)]
        for rad, n, off in ((0.5, 6, 0.0), (1.0, 6, np.pi / 6)):
            ring += [(rad * np.cos(off + 2 * np.pi * k / n), rad * np.sin(off + 2 * np.pi * k / n))
                     for k in range(n)]
        self.disc = np.array([(x * work_radius, y * work_radius, 0.0) for x, y in ring])
        self.target = None
        self.work = None
        self.streak = 0
        self.switches = 0
        self.last = {}

    # ---- 기구학 ----
    def _fk(self, q):
        self.d.qpos[:] = q
        mujoco.mj_kinematics(self.m, self.d)
        mujoco.mj_comPos(self.m, self.d)
        mujoco.mj_camlight(self.m, self.d)   # 카메라 위치는 kinematics만으로는 계산되지 않음

    def _camera_pose(self, q):
        self._fk(q)
        return self.d.cam_xpos[self.cam].copy(), self.d.cam_xmat[self.cam].reshape(3, 3).copy()

    def aim(self, q12, point, iters=3):
        """J1, J2를 고정하고 J3(롤), J4(피치)로 LED 광축을 point에 맞춘다. 반환 (q, 오차 deg)."""
        q = np.array([q12[0], q12[1], 0.0, 0.0])
        for _ in range(iters):
            self._fk(q)
            R = self.d.xmat[self.arm].reshape(3, 3)        # J3=0일 때 손목 좌표 = 팔 좌표
            v = R.T @ (point - self.d.site_xpos[self.emitter])
            v /= np.linalg.norm(v)
            # 광축 = (sin q4, cos q4 sin q3, -cos q4 cos q3)  (모두 0이면 -Z)
            q[3] = np.clip(np.arcsin(np.clip(v[0], -1, 1)), *self.lim[3])
            q[2] = np.clip(np.arctan2(v[1], -v[2]), *self.lim[2])
        self._fk(q)
        e = self.d.site_xpos[self.emitter]
        ax = -self.d.site_xmat[self.emitter].reshape(3, 3)[:, 2]
        v = point - e
        err = np.degrees(np.arccos(np.clip(ax @ v / np.linalg.norm(v), -1, 1)))
        return q, err

    # ---- 손 추정 ----
    def estimate_hand(self, hand, q):
        """MediaPipe 형식 손 하나 -> 3D 추정. 손바닥 길이 가정으로 거리(스케일)를 정한다."""
        lm = np.asarray(hand["landmarks"], float)
        c, R = self._camera_pose(q)
        u, v = lm[:, 0] * self.w, lm[:, 1] * self.h
        s = 1 + lm[:, 2] * self.w / self.f                  # 손목 대비 깊이 비
        if np.any(s <= 0.2):
            return None
        a = np.column_stack([(u - self.w / 2) / self.f, -(v - self.h / 2) / self.f, -np.ones(21)]) * s[:, None]
        scales = [L / np.linalg.norm(a[i] - a[j]) for (i, j), L in PALM_BONES.items()
                  if np.linalg.norm(a[i] - a[j]) > 1e-6]
        if not scales:
            return None
        pts = c + (a * np.median(scales)) @ R.T
        d = pts[9] - pts[0]
        d[2] = 0
        if np.linalg.norm(d) < 1e-6:
            return None
        d /= np.linalg.norm(d)
        work = pts[[8, 12]].mean(0) + d * self.work_ahead
        work[2] = 0.0
        # 캡슐: 손가락 마디, 손바닥(굵게), 팔뚝(손목 뒤로 25 cm, 위로 8 cm)
        A, B, r = [], [], []
        for i, j in HAND_CONNECTIONS:
            A.append(pts[i]); B.append(pts[j]); r.append(0.010)
        for i, j in PALM_EDGES:
            A.append(pts[i]); B.append(pts[j]); r.append(0.020)
        A.append(pts[0]); B.append(pts[0] - d * 0.25 + np.array([0, 0, 0.08])); r.append(0.035)
        return HandEstimate(pts, d, work, (np.array(A), np.array(B), np.array(r)))

    # ---- 후보 평가 ----
    def evaluate(self, q12, hand, work, q_now):
        q, err = self.aim(q12, work)
        e = self.d.site_xpos[self.emitter].copy()
        ax = -self.d.site_xmat[self.emitter].reshape(3, 3)[:, 2]
        pivot = self.d.site_xpos[self.pivot].copy()
        cam_c = self.d.cam_xpos[self.cam].copy()
        cam_R = self.d.cam_xmat[self.cam].reshape(3, 3).copy()
        A, B, r = hand.capsules

        pts = work + self.disc
        dist = _seg_dist(e[None, None], pts[:, None], A[None], B[None])          # (K, C)
        blocked = (dist < r[None]).any(1)
        vec = pts - e
        off_axis = np.arccos(np.clip(vec @ ax / np.linalg.norm(vec, axis=1), -1, 1))
        lit = ~blocked & (off_axis < self.half_angle)
        shadow = float(blocked.mean())

        clearance = float((_seg_dist(pivot[None], e[None], A, B) - r).min())  # 헤드와 손 사이 거리
        incl = np.degrees(np.arccos(np.clip(-(work - e)[2] / np.linalg.norm(work - e), -1, 1)))
        loc = (hand.points[[0, 8, 12]] - cam_c) @ cam_R                        # 손목, 검지 끝, 중지 끝
        depth = -loc[:, 2]
        uu = self.w / 2 + self.f * loc[:, 0] / np.maximum(depth, 1e-6)
        vv = self.h / 2 - self.f * loc[:, 1] / np.maximum(depth, 1e-6)
        in_view = (depth > 0) & (uu > 0) & (uu < self.w) & (vv > 0) & (vv < self.h)
        move_s = float(np.max(np.abs(q - q_now)) / self.speed)

        cost = (4.0 * shadow + 2.0 * (1 - lit.mean()) * (1 - shadow)  # 그림자, 빛 범위 밖
                + 0.3 * move_s                                       # 이동 시간(초)
                + 0.03 * err                                         # 조준 오차(도)
                + 0.01 * max(0.0, incl - 45)                         # 너무 비스듬한 빛
                + (3.0 if clearance < self.min_clearance else 0.0)   # 헤드가 손에 너무 가까움
                + 0.5 * (3 - in_view.sum()))                         # 손이 화면 밖으로 나감(추적 끊김)
        return Candidate(q, cost, shadow, err, move_s,
                         {"clearance_m": clearance, "incline_deg": incl, "in_view": int(in_view.sum()),
                          "lit": float(lit.mean())})

    def _self_collision(self, q):
        self.d.qpos[:] = q
        mujoco.mj_fwdPosition(self.m, self.d)
        for i in range(self.d.ncon):
            c = self.d.contact[i]
            names = (self.m.geom(int(c.geom1)).name, self.m.geom(int(c.geom2)).name)
            if c.dist <= 0 and not any(n in ("desk", "workpiece") or n.startswith("hand") for n in names):
                return True
        return False

    # ---- 매 주기 호출 ----
    def update(self, hands, q_now):
        """인식 결과와 현재 관절로 관절 목표를 정한다. 손이 없으면 지금 목표를 유지한다."""
        q_now = np.asarray(q_now, float)
        if self.target is None:
            self.target = q_now.copy()
        if not hands:
            self.last = {"state": "손 없음: 유지"}
            return self.target
        hand = self.estimate_hand(hands[0], q_now)
        if hand is None:
            self.last = {"state": "손 추정 실패: 유지"}
            return self.target
        # 작업 지점 평활화(손이 크게 옮겨 가면 바로 따라감)
        if self.work is None or np.linalg.norm(hand.work - self.work) > 0.08:
            self.work = hand.work
        else:
            self.work = 0.6 * self.work + 0.4 * hand.work

        cur = self.evaluate(self.target[:2], hand, self.work, q_now)   # J1, J2 유지 + 손목 재조준
        self._fk(self.target)                                          # 지금 목표 그대로의 조준 오차
        e = self.d.site_xpos[self.emitter]
        ax = -self.d.site_xmat[self.emitter].reshape(3, 3)[:, 2]
        v = self.work - e
        held_err = np.degrees(np.arccos(np.clip(ax @ v / np.linalg.norm(v), -1, 1)))

        if cur.shadow <= self.shadow_ok and cur.detail["clearance_m"] >= self.min_clearance:
            self.streak = 0
            if held_err > 8.0:                                # 손목만 다시 조준
                self.target = cur.q
                state = "그림자 적음: 손목만 재조준"
            else:
                state = "그림자 적음: 유지"
            self.last = {"state": state, "current": cur, "work": self.work, "hand": hand}
            return self.target

        cands = sorted((self.evaluate(g, hand, self.work, q_now) for g in self.grid), key=lambda c: c.cost)
        best = next((c for c in cands[:8] if not self._self_collision(c.q)), cands[0])
        if best.cost < cur.cost - self.margin:
            self.streak += 1
        else:
            self.streak = 0
        state = f"그림자 {cur.shadow:.0%}: 후보 확인 {self.streak}/{self.confirm}"
        if self.streak >= self.confirm:
            self.target = best.q
            self.streak = 0
            self.switches += 1
            state = f"이동: 그림자 {cur.shadow:.0%} -> {best.shadow:.0%} (추정)"
        self.last = {"state": state, "current": cur, "best": best, "work": self.work, "hand": hand}
        return self.target
