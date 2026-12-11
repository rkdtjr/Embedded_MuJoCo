"""planner.py 시험 (화면 없음).

    python test_planner.py            # 고정 자세 vs 플래너 비교 표 + 움직이는 손 시나리오
    python test_planner.py --render   # 그림(PNG)과 움직임(GIF)도 저장 -> planner_out/ (Pillow 필요)

평가(정답 사용): LED에서 작업물 윗면 5x5 점으로 광선을 쏴서 손에 막힌 비율 = "손 그림자 비율".
플래너는 정답을 쓰지 않는다. 입력은 가짜 MediaPipe 손 21점과 관절 각도뿐이다.
시나리오: 사용자가 작업물 가운데에서 작업한다(손가락 끝 바로 앞이 작업물 가운데가 되게 손을 둠).
비교 대상 "조준만 하는 스탠드": J2 중립(0)에서 J1, J4로 작업물을 조준하고 그대로 둔다.
"""
import argparse
import time
from pathlib import Path

import mujoco
import numpy as np

from fake_perception import FakePerception
from planner import ShadowPlanner
from run_lamp import Lamp

HZ = 50
PLAN_EVERY = 5                      # 플래너 10 Hz
WORK = np.array([0.22, 0.0])        # 작업물 가운데(config workpiece_xy_mm)
OUT = Path(__file__).resolve().parent / "planner_out"


def hand_pose_for(work_xy, yaw, z):
    """작업 지점이 손가락 끝 앞에 오도록 손바닥 중심 위치를 정한다(손 모양 기준 근사)."""
    c, s = np.cos(yaw), np.sin(yaw)
    off = np.array([0.127, 0.018])                 # 손바닥 중심 -> 작업 지점(손 좌표)
    xy = np.asarray(work_xy) - np.array([c * off[0] - s * off[1], s * off[0] + c * off[1]])
    return np.array([xy[0], xy[1], z])


def gt_shadow(lamp):
    """정답 평가: 작업물 윗면 25점 중 손에 막힌 비율, 빛을 받는 비율, 광축과 작업물 가운데 사이 각도."""
    m, d = lamp.model, lamp.data
    mujoco.mj_forward(m, d)
    g = m.geom("workpiece").id
    size = m.geom_size[g]
    top = d.geom_xpos[g] + np.array([0, 0, size[2] + 1e-3])
    grid = np.linspace(-0.9, 0.9, 5)
    pts = top + np.array([[a * size[0], b * size[1], 0] for a in grid for b in grid])
    e = d.site("emitter").xpos.copy()
    ax = lamp.axis()
    head = m.body("head_body").id
    half = np.radians(lamp.cfg["led_half_angle_deg"])
    gid = np.array([-1], dtype=np.int32)
    hand = lit = 0
    for p in pts:
        vec = p - e
        dist = mujoco.mj_ray(m, d, e, vec, None, 1, head, gid)
        blocked = 0 <= dist < 0.999 and int(gid[0]) != g
        if blocked and m.geom(int(gid[0])).name.startswith("hand"):
            hand += 1
        if not blocked and np.arccos(np.clip(ax @ vec / np.linalg.norm(vec), -1, 1)) < half:
            lit += 1
    c = top - e
    aim = np.degrees(np.arccos(np.clip(ax @ c / np.linalg.norm(c), -1, 1)))
    return hand / len(pts), lit / len(pts), aim


def head_hand_gap(lamp, fp):
    """헤드(피벗, LED, 카메라)와 손 21점 사이 최소 거리(m, 정답). 손 두께는 빼지 않음."""
    pts = fp.hand_world_points()
    head = np.array([lamp.data.site(n).xpos for n in ("head_pivot", "emitter", "camera_site")])
    return float(np.linalg.norm(pts[:, None] - head[None], axis=2).min())


def set_work(lamp, xy):
    """평가 대상 작업물(50x50x20 mm 상자)을 작업 지점으로 옮긴다."""
    lamp.model.geom_pos[lamp.model.geom("workpiece").id][:2] = xy


def start_pose(lamp, work_xy):
    lamp.reset()                                   # aim()이 이전 목표의 J2를 쓰지 않게 초기화
    q0, _ = lamp.aim((*work_xy, 0.02))             # 조준만 하는 스탠드: J2 중립에서 작업물 조준
    return q0


def run_static(lamp, work_xy, yaw, z, seconds=5.0, use_planner=True, noise=0.0, drop=0.0, seed=0):
    set_work(lamp, work_xy)
    lamp.reset(start_pose(lamp, work_xy))
    lamp.set_hand(hand_pose_for(work_xy, yaw, z), yaw)
    fp = FakePerception(lamp, noise_px=noise, drop_prob=drop, seed=seed)
    pl = ShadowPlanner(lamp.model, lamp.cfg)
    before = gt_shadow(lamp)
    settle, contacts, gap, cpu = None, set(), 1.0, []
    for k in range(int(seconds * HZ)):
        if use_planner and k % PLAN_EVERY == 0:
            hands = fp.hands()
            t0 = time.perf_counter()
            lamp.set_target(pl.update(hands, lamp.data.qpos.copy()))
            cpu.append(time.perf_counter() - t0)
        lamp.tick()
        contacts.update(c for c in lamp.contacts() if "desk" not in c)
        gap = min(gap, head_hand_gap(lamp, fp))
        if k % PLAN_EVERY == 0:
            if gt_shadow(lamp)[0] <= 0.1:
                settle = k / HZ if settle is None else settle
            else:
                settle = None
    after = gt_shadow(lamp)
    set_work(lamp, WORK)
    return {"before": before, "after": after, "q": np.degrees(lamp.data.qpos), "switches": pl.switches,
            "settle": settle, "contacts": sorted(contacts), "gap": gap, "cpu": cpu}


WORKS = [(0.15, 0.0), (0.22, 0.0), (0.30, 0.0), (0.20, 0.12), (0.20, -0.12), (0.28, 0.10)]
YAWS = (180, 135, -135, 90, -90)        # 손가락 방향(0이면 +X). 180 = 사용자가 앞에서 스탠드 쪽으로 손을 뻗음
HEIGHTS = (0.06, 0.10)                  # 손바닥 중심 높이(m)
RENDER_CASES = [("static_front", (0.15, 0.0), 180, 0.10),   # (파일 이름, 작업 지점, 손 방향 deg, 손 높이 m)
                ("static_diag", (0.15, 0.0), 135, 0.10)]


def table(lamp, noise=0.0, drop=0.0, show_rows=True):
    print(f"\n[정지한 손] 작업 지점 {len(WORKS)}곳 x 손 방향 {len(YAWS)} x 높이 {len(HEIGHTS)} = "
          f"{len(WORKS) * len(YAWS) * len(HEIGHTS)}개. 인식 노이즈 {noise}px, 실패 {drop:.0%}, 5초, 플래너 10 Hz")
    if show_rows:
        print("작업 지점(mm)  손방향 높이 | 조준만 그림자 | 플래너 그림자 빛받음 조준오차 | 이동 안정 헤드-손  최종 관절(deg)")
    rows, cpu, gaps, contacts = [], [], [], 0
    for wi, w in enumerate(WORKS):
        for yaw in YAWS:
            for z in HEIGHTS:
                r = run_static(lamp, np.array(w), np.radians(yaw), z, noise=noise, drop=drop,
                               seed=wi * 1000 + abs(yaw) * 3 + int(z * 100))
                b, a = r["before"], r["after"]
                rows.append((b[0], a[0], a[1], a[2], r["switches"]))
                cpu += r["cpu"]
                gaps.append(r["gap"])
                contacts += bool(r["contacts"])
                if show_rows and (b[0] > 0.1 or a[0] > 0.1):
                    st = f"{r['settle']:.1f}s" if r["settle"] is not None else "-"
                    print(f"({w[0]*1000:3.0f},{w[1]*1000:4.0f})  {yaw:6}° {z*100:3.0f}cm | {b[0]:12.0%} | "
                          f"{a[0]:12.0%} {a[1]:6.0%} {a[2]:6.1f}° | {r['switches']:3} {st:>5} {r['gap']*1000:4.0f}mm  "
                          f"{np.round(r['q']).astype(int)}" + (f" 접촉 {r['contacts']}" if r["contacts"] else ""))
    b, a, lit, aim, sw = np.array(rows).T
    n = len(b)
    print(f"요약: 평균 손 그림자 {b.mean():.1%} -> {a.mean():.1%} | 그림자 10% 초과 {int((b > .1).sum())}/{n} -> "
          f"{int((a > .1).sum())}/{n} | 25% 초과 {int((b > .25).sum())} -> {int((a > .25).sum())} | "
          f"플래너 빛받음 평균 {lit.mean():.0%}, 조준오차 최대 {aim.max():.1f}° | 자세 변경 평균 {sw.mean():.1f}회, "
          f"헤드-손 최소 {min(gaps)*1000:.0f}mm, 구조 접촉 {contacts}건 | 플래너 계산 중앙 {np.median(cpu)*1000:.0f}ms, "
          f"최대 {max(cpu)*1000:.0f}ms")
    worse = [(i, x, y) for i, (x, y) in enumerate(zip(b, a)) if y > x + 0.04]
    if worse:
        print(f"  플래너가 더 나빠진 경우 {len(worse)}건")


def moving_hand(t):
    """20초 시나리오: 손 방향이 바뀌고 작업 지점이 조금씩 옮겨 간다."""
    keys = [(0, 180, 0.00), (4, 180, 0.00), (6, 130, 0.03), (10, 130, 0.03), (12, -130, -0.03),
            (16, -130, -0.03), (18, 180, 0.0), (20, 180, 0.0)]
    ts = [k[0] for k in keys]
    yaw = np.radians(np.interp(t, ts, [k[1] if k[1] > 0 else k[1] + 360 for k in keys]))
    y = np.interp(t, ts, [k[2] for k in keys])
    work = WORK + np.array([0, y])
    return hand_pose_for(work, yaw, 0.06), yaw, work


def run_moving(lamp, use_planner, noise=1.0, drop=0.05, seconds=20.0, frames=None):
    lamp.reset(start_pose(lamp, WORK))
    fp = FakePerception(lamp, noise_px=noise, drop_prob=drop, seed=1)
    pl = ShadowPlanner(lamp.model, lamp.cfg)
    shadows, gaps = [], []
    for k in range(int(seconds * HZ)):
        t = k / HZ
        pos, yaw, work = moving_hand(t)
        lamp.set_hand(pos, yaw)
        # 작업물도 작업 지점을 따라 옮김(평가 대상)
        set_work(lamp, work)
        if use_planner and k % PLAN_EVERY == 0:
            lamp.set_target(pl.update(fp.hands(), lamp.data.qpos.copy()))
        lamp.tick()
        if k % PLAN_EVERY == 0:
            shadows.append(gt_shadow(lamp)[0])
            gaps.append(head_hand_gap(lamp, fp))
            if frames is not None and k % 10 == 0:
                frames.append(render_pair(lamp, fp, f"{'플래너' if use_planner else '고정'} t={t:4.1f}s "
                                                     f"그림자 {shadows[-1]:.0%}"))
    set_work(lamp, WORK)
    s = np.array(shadows)
    return {"mean": s.mean(), "over": (s > 0.1).mean(), "switches": pl.switches, "gap": min(gaps), "series": s}


# ---- 그림 ----
_R = {}


def render_pair(lamp, fp, label):
    from PIL import Image, ImageDraw, ImageFont
    m, d = lamp.model, lamp.data
    if "r" not in _R:
        _R["r"] = mujoco.Renderer(m, 480, 640)
        cam = mujoco.MjvCamera()
        cam.lookat[:] = (0.16, 0.0, 0.12)
        cam.distance, cam.azimuth, cam.elevation = 0.75, -150, -28
        _R["cam"] = cam
        try:
            _R["font"] = ImageFont.truetype("malgun.ttf", 20)
        except OSError:
            _R["font"] = ImageFont.load_default()
    mujoco.mj_forward(m, d)
    r = _R["r"]
    r.update_scene(d, camera=_R["cam"])
    world = Image.fromarray(r.render())
    r.update_scene(d, camera="head_camera")
    head = Image.fromarray(fp.draw(r.render(), fp.hands(), [])).resize((320, 240))
    img = Image.new("RGB", (960, 480), "white")
    img.paste(world, (0, 0))
    img.paste(head, (640, 0))
    dr = ImageDraw.Draw(img)
    dr.text((10, 10), label, fill="white", font=_R["font"])
    dr.text((650, 250), "헤드 카메라(인식 결과)", fill="black", font=_R["font"])
    return img


def render(lamp):
    OUT.mkdir(exist_ok=True)
    from PIL import Image
    for name, work, yaw, z in RENDER_CASES:
        work, y = np.array(work), np.radians(yaw)
        set_work(lamp, work)
        lamp.reset(start_pose(lamp, work))
        lamp.set_hand(hand_pose_for(work, y, z), y)
        fp = FakePerception(lamp)
        before = render_pair(lamp, fp, f"조준만 하는 스탠드: 손 그림자 {gt_shadow(lamp)[0]:.0%}")
        r = run_static(lamp, work, y, z)                  # 끝나면 작업물이 기본 위치로 돌아가므로 다시 옮겨서 그림
        set_work(lamp, work)
        after = render_pair(lamp, fp, f"플래너 5초 후: 손 그림자 {r['after'][0]:.0%}")
        set_work(lamp, WORK)
        both = Image.new("RGB", (960, 960), "white")
        both.paste(before, (0, 0))
        both.paste(after, (0, 480))
        both.save(OUT / f"{name}.png")
        print("저장:", OUT / f"{name}.png")
    for name, use in (("moving_planner", True), ("moving_fixed", False)):
        frames = []
        run_moving(lamp, use, frames=frames)
        frames = [f.resize((720, 360)) for f in frames]
        frames[0].save(OUT / f"{name}.gif", save_all=True, append_images=frames[1:], duration=200, loop=0)
        print("저장:", OUT / f"{name}.gif")


if __name__ == "__main__":
    p = argparse.ArgumentParser()
    p.add_argument("--render", action="store_true")
    a = p.parse_args()
    lamp = Lamp(cad=True)
    table(lamp)
    table(lamp, noise=2.0, drop=0.1, show_rows=False)
    print("\n[움직이는 손] 20초, 손 방향 180°→130°→-130°→180°, 작업 지점 좌우 ±3cm, 노이즈 1px, 실패 5%")
    for name, use in (("고정 스탠드", False), ("플래너", True)):
        r = run_moving(lamp, use)
        print(f"{name:6}: 평균 그림자 {r['mean']:.0%}, 그림자 10% 초과 시간 {r['over']:.0%}, "
              f"자세 변경 {r['switches']}회, 헤드-손 최소 {r['gap'] * 1000:.0f}mm")
    if a.render:
        render(lamp)
