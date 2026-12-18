"""스탠드 파트별 STEP/STL과 조립 STEP 생성 + 간섭 검사.

.venv\\Scripts\\python.exe cad_lamp.py           생성 + 검사
모든 좌표는 중립 자세의 조립 좌표(mm). 기둥 수직, J2 높이 280, 링크 230 전용.
서보/카메라/Pi 치수는 공칭값이다. 출력 전에 실물을 재서 아래 상수를 고칠 것.
"""
import csv
import itertools
import json
import math
import shutil
import sys
import tempfile
from pathlib import Path

from build123d import (Axis, Box, Compound, Cylinder, Polygon, Pos, Rot, export_step, export_stl, extrude,
                       import_step)

from lamp_model import HERE, load_config

OUT = HERE / "cad"
PLA = 1.24e-3            # g/mm^3
H, L = 280.0, 230.0      # J2 높이, J2~J3 거리
CW_X = 80.0

# MG996R: Tower Pro 데이터시트 도면(몸체 폭 20, 몸체 높이 36.6, 귀 밑면 26.6, 혼 포함 47.6, 귀 53.6).
# 길이는 본문 40.7(도면 40.3보다 큼). 귀 두께, 귀 구멍 간격, 축 위치, 혼은 도면에 없어 일반값.
MG = dict(l=40.7, w=20.0, top=36.6, tab_z=26.6, tab_t=2.5, tab_l=53.6, hole_l=49.5, hole_w=10.0,
          off=10.1, face=47.6, horn_d=20.0, horn_t=2.5, horn_r=7.0)
# SG90: Tower Pro 데이터시트 도면(귀 밑면 16, 혼 포함 31, 귀 32.2). 몸체는 도면 22.2 x 11.8보다
# 조금 크게 둬서 제조사 차이를 흡수. 몸체 높이, 귀 두께, 구멍 간격, 축 위치는 도면에 없어 일반값.
SG = dict(l=22.7, w=12.2, top=22.7, tab_z=16.0, tab_t=2.5, tab_l=32.3, hole_l=27.8, off=5.4, face=31.0)
# 카메라 모듈 3(표준): 공식 도면 RP-008153. 보드 25 x 23.862 x 1.12, 구멍 지름 2.2, 간격 21 x 12.5,
# 아래쪽(커넥터) 구멍 줄은 아래 모서리에서 2.0, 렌즈 중심은 아래 모서리에서 14.4, 전체 두께 11.3.
CAM = dict(w=25.0, h=23.862, t=1.12, lens_from_bottom=14.4, hole_rows=(2.0, 14.5), hole_dx=21.0,
           total=11.3, back=2.75)
PRINT_LIMIT = (236, 236, 236)   # 프린터 256^3에서 사방 10 mm 여유
FIT = 0.3                # 편측 여유: 서보 주머니
SG_SLOT = 7.0            # SG90 양날 혼 홈 폭(2026-12-07 사용자 요청으로 6 -> 7)
SG_HUB = 8.0             # SG90 혼 가운데 둥근 부분 여유 지름
FIT_FIX = 0.2            # 편측 여유: 끼워서 나사로 고정하는 곳(기둥-브래킷, 암 이음)
FIT_TURN = 0.2           # 편측 여유: 도는 곳(J2 핀)
J2_BORE = 7.0            # 06 축 가운데 관통 구멍: 서보 축 끝, 가운데 나사 머리, 드라이버 통로
PIN_D = 16.1 - 2 * 0.2   # 11 핀 축 지름(브래킷 구멍 16.1, 06 소켓 16.1에서 편측 0.2)
PIN_SCREWS = [(10 * math.cos(math.radians(a)), 10 * math.sin(math.radians(a))) for a in (45, 225)]
HORN_SEAT_J2 = -2.5      # 06: 혼 나사(M3x15) 머리 면 y. 실측 혼(47)이면 스페이서 없이 2.5 mm 물리고, 끝이 서보 윗면(40.7)에 안 닿음
HORN_SEAT_J1 = 62.5      # 03: 혼 나사(M3x15) 머리가 앉는 면 z (예전 돌출 윗면 64에서 1.5 mm 깊게)
FIT_SLIDE = 0.3          # 편측 여유: 미는 곳(도브테일, 무게추 홀더)


def bx(x0, x1, y0, y1, z0, z1):
    return Pos((x0 + x1) / 2, (y0 + y1) / 2, (z0 + z1) / 2) * Box(x1 - x0, y1 - y0, z1 - z0)


def cz(d, x, y, z0, z1):
    return Pos(x, y, (z0 + z1) / 2) * Cylinder(d / 2, z1 - z0)


def cy(d, x, z, y0, y1):
    return Pos(x, (y0 + y1) / 2, z) * Rot(90, 0, 0) * Cylinder(d / 2, y1 - y0)


def cx(d, y, z, x0, x1):
    return Pos((x0 + x1) / 2, y, z) * Rot(0, 90, 0) * Cylinder(d / 2, x1 - x0)


def around(r, n=4, start=45):
    return [(r * math.cos(math.radians(start + 360 / n * i)),
             r * math.sin(math.radians(start + 360 / n * i))) for i in range(n)]


def dovetail(z0, z1, gap=0.0):
    """기둥 -Y면의 도브테일(바깥이 넓음). gap은 슬롯 쪽 편측 여유."""
    y0, y1 = -17.4, -21.9 - gap
    pts = [(-5 - gap, y0), (5 + gap, y0), (8 + gap, y1), (-8 - gap, y1)]
    return Pos(0, 0, z0) * extrude(Polygon(*pts, align=None), amount=z1 - z0, dir=(0, 0, 1))


def screw(axis, x, y, z, sign, length=12):
    """M3x12. (x, y, z)는 머리 밑면, sign은 나사 끝이 향하는 쪽. 몸통은 2.7로 그려 자가체결 물림을 제외."""
    f = {"x": lambda d, a, b: cx(d, y, z, a, b), "y": lambda d, a, b: cy(d, x, z, a, b),
         "z": lambda d, a, b: cz(d, x, y, a, b)}[axis]
    p = {"x": x, "y": y, "z": z}[axis]
    return (f(2.7, *sorted((p - 1 * sign, p + length * sign)))
            + f(5.5, *sorted((p - 3 * sign, p))))


# ---------- 구매품(위치 확인용) ----------
# J1 MG996R 실측(2026-12-07): 바닥~귀 밑면 30, 귀 두께 2, 귀 위 경사 1, 그 위 2 -> 몸체 높이 35,
# 몸체 윗면~톱니 축 끝 6.5.
# 혼 바깥면 높이(서보 바닥 기준): J2 실측에서 역산. v3 05(귀 안쪽면 y=26.5, 귀 위 1 mm 돌기 때문에 1 mm 덜 들어감)에서
# 동봉 혼 바깥면이 브래킷 안쪽 면(y=12.5)과 같았음 -> 서보 바닥 y = 26.5 + 1 + 32 = 59.5 -> 동봉 혼 바깥면 47.
# 금속 혼은 서보 쪽 돌출이 1 mm 짧아(전체 4.5 vs 5.5) 약 46, 측정 오차를 감안해 45.5로 둔다. 혼 도착 후 실측 필요.
# 2026-12-09 실측: 몸체 윗면 40.7, 금속 혼을 끼운 혼 바깥면 47 (둘 다 서보 바닥 기준)
J1 = dict(tab_z=30.0, tab_t=2.0, top=40.7, horn_face=47.0)
J1_RAISE = -4.2                      # 서보를 베이스 홈에 4.2 mm 묻음: 몸체 윗면이 02 천장 아랫면(46)보다 1.5 mm 아래
J1_Z0 = 8.0 + J1_RAISE               # 서보 바닥 z
J1_HORN_TOP = J1_Z0 + J1["horn_face"]   # 금속 혼 바깥면 z (추정)
J1_SPACER = 8.0 + MG["face"] - J1_HORN_TOP   # 혼과 03 턴테이블 혼 자리 사이를 채우는 두께


# MG996R 선 나오는 돌출: 축 쪽 끝면, 바닥 쪽(2026-12-09 사용자 확인). 크기는 추정(실측 필요)
CABLE_STUB = dict(out=3.0, h=5.0, w=6.0)


def cable_stub(c, z0):
    """축이 Z인 서보(J1, 더미)용: 몸체 +X 끝면(축 쪽) 바닥 쪽 돌출."""
    e = c + MG["l"] / 2
    return bx(e, e + CABLE_STUB["out"], -CABLE_STUB["w"] / 2, CABLE_STUB["w"] / 2, z0, z0 + CABLE_STUB["h"])


def mg996r_j1(z0=J1_Z0):
    c = -MG["off"]
    s = bx(c - MG["l"] / 2, c + MG["l"] / 2, -MG["w"] / 2, MG["w"] / 2, z0, z0 + J1["top"])
    s += bx(c - MG["tab_l"] / 2, c + MG["tab_l"] / 2, -MG["w"] / 2, MG["w"] / 2,
            z0 + J1["tab_z"], z0 + J1["tab_z"] + J1["tab_t"])
    for a, b in itertools.product((-1, 1), (-1, 1)):
        s -= cz(4.4, c + a * MG["hole_l"] / 2, b * MG["hole_w"] / 2, z0 + J1["tab_z"] - 1, z0 + J1["tab_z"] + 4)
    s += cable_stub(c, z0)
    return s + cz(9, 0, 0, z0 + J1["top"] - 1, J1_HORN_TOP - METAL_HORN["total"])


def j1_spacer(t=None):
    """금속 혼과 03 턴테이블 사이 스페이서. 두께는 혼 실측 후 골라 쓴다(hardware/extras에 여러 두께)."""
    t = J1_SPACER if t is None else t
    top = 8.0 + MG["face"]
    p = cz(MG["horn_d"], 0, 0, top - t, top) - cz(7, 0, 0, top - t - 1, top + 1)
    for x, y in around(MG["horn_r"], start=0):
        p -= cz(3.4, x, y, top - t - 1, top + 1)
    return p


J2_FACE = 8.0                       # 혼 바깥면 y
# J2는 동봉 원형 혼(지름 20, 판 2.5, 서보 쪽 돌출 지름 8 x 3). 이전 05에서 혼 바깥면이 브래킷 안쪽 면과\n# 같은 높이였음(2026-12-07 실측). 귀 돌기 홈(약 1 mm)에 더해 서보를 2 mm 팔 쪽으로 당긴다(사용자 요청).
J2_HORN_DROP = 4.0   # 2026-12-08: 혼 바깥면 높이 42~47(서보 바닥 기준)을 스페이서 0~3 mm + 06 이동(-2~+2.4)으로 모두 맞추도록 4 mm
J2_BOT = J2_FACE + MG["face"] - J2_HORN_DROP   # 서보 바닥 y
# 실측: 서보 귀 밑면 쪽에 약 1 mm 돌기. 브래킷의 귀 닿는 면에 이 깊이로 홈을 판다.
J2_EAR_RELIEF = 1.3
J2_TAB = J2_BOT - MG["tab_z"] - MG["tab_t"]  # 귀 안쪽면 y (브래킷에 닿는 면)


def mg996r_j2():
    """J2 참고 서보(실측 치수). 귀 윗면(축 쪽)이 05 바깥면(y=J2_TAB)에 닿는다."""
    c = H - MG["off"]
    w = MG["w"] / 2
    bot = J2_TAB + J1["tab_z"] + J1["tab_t"]
    s = bx(-w, w, bot - J1["top"], bot, c - MG["l"] / 2, c + MG["l"] / 2)
    s += bx(-w, w, J2_TAB, J2_TAB + J1["tab_t"], c - MG["tab_l"] / 2, c + MG["tab_l"] / 2)
    for a, b in itertools.product((-1, 1), (-1, 1)):
        s -= cy(4.4, b * MG["hole_w"] / 2, c + a * MG["hole_l"] / 2, J2_TAB - 1, J2_TAB + 4)
    e = c + MG["l"] / 2                       # 선 쪽 끝(축 쪽, 위), 돌출은 서보 바닥 쪽
    s += bx(-CABLE_STUB["w"] / 2, CABLE_STUB["w"] / 2, bot - CABLE_STUB["h"], bot, e, e + CABLE_STUB["out"])
    return s + cy(9, 0, H, bot - J1["horn_face"] + METAL_HORN["total"], bot - J1["top"] + 1)


SG_BOT = L - 61.0                   # SG90 바닥 x (축은 +X, 팔 방향)
SG_C = H - SG["off"]                # SG90 몸체 중심 z
SG_FACE = SG_BOT + SG["face"]       # 혼 바깥면 x
TAB_X = SG_BOT + SG["tab_z"]        # 귀 뒷면 x (마운트에 닿는 면)


def sg90():
    w = SG["w"] / 2
    s = bx(SG_BOT, SG_BOT + SG["top"], -w, w, SG_C - SG["l"] / 2, SG_C + SG["l"] / 2)
    s += bx(TAB_X, TAB_X + SG["tab_t"], -w, w, SG_C - SG["tab_l"] / 2, SG_C + SG["tab_l"] / 2)
    return s + cx(5, 0, H, SG_BOT + SG["top"] - 1, SG_FACE - 1.5)


# ---------- 출력 파트 ----------
def base():
    p = bx(-90, 90, -80, 80, 0, 8)
    c = -MG["off"]
    w, half = MG["w"] / 2 + FIT, MG["l"] / 2 + FIT
    for s in (-1, 1):
        a = c + s * (MG["l"] / 2 + FIT)
        b = c + s * (MG["tab_l"] / 2 + 1)
        p += bx(min(a, b), max(a, b), -MG["w"] / 2, MG["w"] / 2, 7, J1_Z0 + J1["tab_z"])
    for s, t in itertools.product((-1, 1), (-1, 1)):
        p -= cz(2.8, c + s * MG["hole_l"] / 2, t * MG["hole_w"] / 2, J1_Z0 + J1["tab_z"] - 9, J1_Z0 + J1["tab_z"] + 1)
        p -= cz(3.4, s * 80, t * 70, -1, 9)
    for x, y in around(54):
        p -= cz(2.8, x, y, -1, 9)
    # 선 경로(서보 선은 축 쪽 = +X 끝 바닥에서 나옴): +X 기둥 안쪽 세로 홈(돌출 통과) -> 옆으로 -> 서보 옆(-Y) 홈
    # -> 02 하우징 벽 밑 -> -X 가장자리. 서보는 베이스에 4.2 mm 묻힘.
    e = c + half
    sw = CABLE_STUB["w"] / 2 + 0.5
    p -= bx(c - half, c + half, -w, w, J1_Z0, 8.1)                       # 서보가 묻히는 홈
    p -= bx(e - 0.5, e + CABLE_STUB["out"] + 0.5, -sw, sw, J1_Z0 - 0.2, J1_Z0 + J1["tab_z"] + 1)
    p -= bx(e - 0.5, e + 6, -18, sw, J1_Z0 - 0.2, 8.1)                  # 돌출에서 옆으로
    p -= bx(-91, e + 6, -18, -12, J1_Z0 - 0.2, 8.1)                     # 서보 옆(-Y)을 따라 -X 가장자리로
    return p


def j1_housing():
    p = cz(96, 0, 0, 8, 51) + cz(120, 0, 0, 8, 12)
    p -= cz(88, 0, 0, 7, 46)
    p -= cz(26, 0, 0, 45, 52)
    p -= bx(-65, -35, -8, 8, 7, 20)          # 전선 출구
    for x, y in around(54):
        p -= cz(3.4, x, y, 7, 13)
    return p


def turntable():
    p = cz(100, 0, 0, 52, 60) + cz(26, 0, 0, 60, 64)
    p -= cz(MG["horn_d"] + 1, 0, 0, 51, 8 + MG["face"])
    p -= cz(7, 0, 0, 51, 65)
    for x, y in around(MG["horn_r"], start=0):
        p -= cz(3.4, x, y, 51, 65)
        p -= cz(6.2, x, y, HORN_SEAT_J1, 65)          # M3x15 머리 자리
    for s, t in itertools.product((-27, 27), (-27, 27)):
        p -= cz(2.8, s, t, 51, 61)
    return p


def mast():
    p = bx(-17.5, 17.5, -17.5, 17.5, 60, 240) + bx(-35, 35, -35, 35, 60, 65)
    p -= bx(-15.1, 15.1, -15.1, 15.1, 59, 241)
    for s, t in itertools.product((-27, 27), (-27, 27)):
        p -= cz(3.4, s, t, 59, 66)
    for y in (-8, 8):
        p -= cx(3.4, y, 230, -20, 20)         # 브래킷 고정(앞뒤 면)
    p += dovetail(150, 216) - bx(-15, 15, -17.4, 15, 140, 220)
    for z in (80, 200):
        p -= cx(12, 0, z, -20, 0)             # 전선 구멍(뒤쪽)
    return p


def j2_bracket():
    p = bx(-17.5, 17.5, -18.5, J2_TAB, 240, 246)
    k = 15.1 - FIT_FIX
    p += bx(-k, k, -k, k, 220, 241)
    p += bx(-17.5, 17.5, 12.5, J2_TAB, 240, 300)
    p += bx(-17.5, 17.5, -18.5, -12.5, 240, 300)
    c, w, half = H - MG["off"], MG["w"] / 2 + FIT, MG["l"] / 2 + FIT
    p -= bx(-w, w, 12, J2_TAB + 1, c - half, c + half)
    p -= bx(-11, 11, -11, 11, 219, 236)       # 전선 공간(플러그 속 비움)
    r = J2_EAR_RELIEF                         # 서보 귀 쪽 1 mm 돌기 자리: 몸체 둘레 테두리 + 귀 구멍 사이 띠
    p -= bx(-w - 1.2, w + 1.2, J2_TAB - r, J2_TAB + 1, c - half - 1.2, c + half + 1.2)
    for s in (-1, 1):
        a, b = c + s * half, c + s * (MG["tab_l"] / 2 + 1)
        p -= bx(-3.4, 3.4, J2_TAB - r, J2_TAB + 1, min(a, b), max(a, b))
    for s, t in itertools.product((-1, 1), (-1, 1)):
        p -= cy(2.8, t * MG["hole_w"] / 2, c + s * MG["hole_l"] / 2, 14, J2_TAB + 1)
    p -= cy(16.1, 0, H, -19, -12)             # 축 핀 자리
    for x, z in PIN_SCREWS:
        p -= cy(2.8, x, H + z, -19, -12)      # 11 핀 고정 M3x8
    for x, z in around(MG["horn_r"], start=0):
        p -= cy(6.2, x, H + z, -19, -12)      # 혼 나사 드라이버 통로
    for y in (-8, 8):
        p -= cx(2.8, y, 230, -15, 15)
    return p


def arm_main():
    p = bx(-100, 110, -10, 10, H - 7.5, H + 7.5) + cy(28, 0, H, -10, 10)
    for a, b in ((-101, -18), (18, 111)):
        p -= bx(a, b, -8.4, 8.4, H - 5.9, H + 5.9)
    p -= cy(MG["horn_d"] + 1, 0, H, J2_FACE, 11)
    p -= cy(J2_BORE, 0, H, -11, 11)           # 가운데 관통: 서보 축 끝과 가운데 나사, 드라이버 통로
    p -= cy(PIN_D + 0.4, 0, H, -11, -3)       # 11 핀 소켓(06은 고정된 핀 위에서 돈다). 깊이 여유로 06이 축 방향 ±2 mm 이동
    for x, z in around(MG["horn_r"], start=0):
        p -= cy(3.4, x, H + z, -11, 11)
        p -= cy(6.2, x, H + z, -11, HORN_SEAT_J2)   # M3x15 머리 자리: 스페이서 0~3 mm에서도 혼에 전부 물림
    for x in (88, 102):
        p -= cz(3.4, x, 0, H + 5, H + 9)      # 앞 링크 이음 나사(위에서)
    for x in (40, 65):
        p -= bx(x - 2, x + 2, -11, 11, H + 2, H + 4.5)   # 케이블 타이
    return p


def arm_wrist():
    """앞 링크 + 롤 손목 마운트. SG90은 앞(+X)에서 끼우고 전선은 튜브로 빠진다."""
    p = bx(110, L - 75, -10, 10, H - 7.5, H + 7.5)
    p += bx(80, 113, -8.4 + FIT_FIX, 8.4 - FIT_FIX, H - 5.9 + FIT_FIX, H + 5.9 - FIT_FIX)
    p += bx(L - 77, TAB_X, -11, 11, H - 24, H + 13)
    p -= bx(112, L - 80, -8.4, 8.4, H - 5.9, H + 5.9)
    w, half = SG["w"] / 2 + FIT, SG["l"] / 2 + FIT
    p -= bx(L - 71, TAB_X + 1, -w, w, SG_C - half, SG_C + half)
    p -= cx(8, 0, H, L - 81, L - 69)                # 전선 구멍
    p -= bx(L - 71, L - 57, -12, 12, H - 12, H + 2) # 전선 빼는 옆창
    for s in (-1, 1):
        p -= cx(1.8, 0, SG_C + s * SG["hole_l"] / 2, TAB_X - 10, TAB_X + 1)
    for x in (88, 102):
        p -= cz(2.8, x, 0, H - 5, H + 9)
    for x in (125, 142):
        p -= bx(x - 2, x + 2, -11, 11, H + 2, H + 4.5)
    return p


COIN_D, COIN_T, COIN_N, COIN_G = 26.5, 2.0, 18, 7.7     # 500원 동전


def counterweight_holder():
    """암에 끼워 미는 무게추 통. 위에서 동전을 넣고 양옆 나사가 빠짐을 막는다."""
    a, b = -CW_X - 20, -CW_X + 20
    p = bx(a, b, -14, 14, H - 15, H + 10.3) + bx(a, b, -17, 17, H + 8, H + 43)
    p -= bx(a - 1, b + 1, -10 - FIT_SLIDE, 10 + FIT_SLIDE, H - 7.5 - FIT_SLIDE, H + 7.5 + FIT_SLIDE)
    p -= bx(a + 1.9, b - 1.9, -13.75, 13.75, H + 10.3, H + 44)
    p -= cz(2.8, -CW_X, 0, H - 16, H - 5)     # 위치 고정 나사(아래에서)
    for s in (-1, 1):
        p -= cy(2.8, -CW_X, H + 39.5, *sorted((s * 13, s * 18)))
    return p


def coins():
    return cx(COIN_D, 0, H + 10.5 + COIN_D / 2, -CW_X - COIN_N * COIN_T / 2, -CW_X + COIN_N * COIN_T / 2)


P_FACE = 25.5                       # 피치 혼 바깥면 y
P_BOT = P_FACE + SG["face"]         # 피치 SG90 바닥 y
P_TAB = P_BOT - SG["tab_z"] - SG["tab_t"]   # 귀 안쪽면 y (브래킷에 닿는 면)
P_C = L - SG["off"]                 # 피치 SG90 몸체 중심 x


def sg90_pitch():
    w = SG["w"] / 2
    s = bx(P_C - SG["l"] / 2, P_C + SG["l"] / 2, P_BOT - SG["top"], P_BOT, H - w, H + w)
    s += bx(P_C - SG["tab_l"] / 2, P_C + SG["tab_l"] / 2, P_TAB, P_TAB + SG["tab_t"], H - w, H + w)
    return s + cy(5, L, H, P_FACE + 1.5, P_BOT - SG["top"] + 1)


def wrist_bracket():
    """롤 혼에 붙어 돌고, 피치 SG90과 헤드를 잡는 요크."""
    f = SG_FACE - 1.5
    p = bx(f, f + 4, -29, P_TAB, H - 9.5, H + 9.5)
    p += bx(f, L + 13, P_TAB - 3, P_TAB, H - 9.5, H + 9.5)
    p += bx(f, L + 7, -29, -26, H - 9.5, H + 9.5)
    p -= bx(f - 1, f + 1.5, -17, 17, H - SG_SLOT / 2, H + SG_SLOT / 2)   # 롤 SG90 양날 혼 자리
    p -= cx(SG_HUB, 0, H, f - 1, f + 1.5)                                # 혼 가운데 둥근 부분
    p -= cx(5, 0, H, f - 1, f + 5)                     # 롤 혼 중심 나사(헤드 조립 전에 앞에서)
    for y in (-12, 12):
        p -= cx(1.2, y, H, f - 1, f + 5)
    half, w = SG["l"] / 2 + FIT, SG["w"] / 2 + FIT
    p -= bx(P_C - half, P_C + half, P_TAB - 4, P_TAB + 1, H - w, H + w)
    for s in (-1, 1):
        p -= cy(1.8, P_C + s * SG["hole_l"] / 2, H, P_TAB - 4, P_TAB + 1)
    return p - cy(3.3, L, H, -30, -25)                 # 반대쪽 M3 축 나사


LED_Y, CAM_Y = -10.0, 10.0
LED_ANCHORS = (-11.0, 11.0)                      # LED 어댑터 나사 x 위치(L 기준)
# LED 모듈(Keyes KS0010, 치수 미확인)이 들어갈 수 있는 빈 공간. 헤드가 ±60° 숙여도 브래킷에 안 닿는 크기.
LED_SPACE = dict(x=(-14.0, 14.0), y=(-21.0, -3.5), z=(-22.0, -9.6))


# HW-269 3W LED 모듈 (2026-12-16 실측): 기판 30 x 22.9 x 1, 한쪽 끝에 Ø5 구멍 2개(간격 15.5),
# LED 중심은 구멍 쪽 끝에서 15 mm, LED가 기판 앞면에서 7.5 mm 튀어나옴, 뒷면 납땜 1.5, 3핀(S + G)은 반대쪽 끝에서 옆으로.
# 배치: 기판 긴 변을 X로, 구멍은 팔 쪽(-X), 핀은 앞쪽(+X). LED는 아래(-Z)를 봄.
# 카메라 시야를 가리지 않도록 LED 중심을 카메라 렌즈에서 Y로 23.5 mm 떨어뜨리고, 기판은 렌즈 앞면(LENS)보다 위에 둔다.
HW = dict(l=30.0, w=22.9, t=1.0, led_x=15.0, led_h=7.5, solder=2.5, hole_d=5.0, hole_dy=15.5, hole_x=3.5)
LED_YC = -12.0                                   # 모듈 중심 y (옆벽이 손목 브래킷 팔(y -26 ~ -29)에 안 닿게)
LED_PLATE = (H - 14.0, H - 9.5)                  # 어댑터 판 z (아래, 위). 위면이 헤드 LED 고정 보스 아랫면
LED_BACK = LED_PLATE[0] - 4.5                    # 모듈 기판 뒷면 z (받침 기둥 3 mm)
LED_X0 = L - HW["led_x"]                         # 구멍 쪽 기판 끝 x


def led_holes():
    return [(LED_X0 + HW["hole_x"], LED_YC + s * HW["hole_dy"] / 2) for s in (-1, 1)]


def hw269():
    """HW-269 참고 모델(위치·간섭 확인용). 핀에 꽂은 듀폰 커넥터까지 포함."""
    b0, b1 = LED_BACK - HW["t"], LED_BACK
    w = HW["w"] / 2
    p = bx(LED_X0, LED_X0 + HW["l"], LED_YC - w, LED_YC + w, b0, b1)
    for x, y in led_holes():
        p -= cz(HW["hole_d"], x, y, b0 - 1, b1 + 1)
    p += cz(20, L, LED_YC, b0 - 1.5, b0)                                  # 별 모양 알루미늄판
    p += cz(8, L, LED_YC, b0 - HW["led_h"], b0 - 1.5)                     # LED 몸체와 렌즈
    p += bx(L + 8, L + 14, LED_YC - 4, LED_YC + 4, b1, b1 + HW["solder"])  # 뒷면 납땜(핀 쪽)
    e = LED_X0 + HW["l"]
    p += bx(e - 2.5, e + 6, LED_YC - 4, LED_YC + 4, b0 - 2.5, b0)         # 직각 핀 헤더
    return p + bx(e + 6, e + 20, LED_YC - 4, LED_YC + 4, b0 - 2.5, b0)    # 듀폰 커넥터


def led_adapter(gap=0.25):
    """13 LED 어댑터(슬라이드식): 헤드(09)의 LED 고정 보스 2개에 M3x8로 붙고(나사 머리는 판 안에 묻힘),
    HW-269 기판은 앞쪽(+X)에서 구멍 쪽 끝부터 레일에 밀어 넣어 끝막이에 닿게 한 뒤 테이프로 고정.
    아래 턱은 기판 가장자리 1 mm만 받쳐 LED 별판(Ø20)에 닿지 않고, 위쪽은 턱 없이 천장까지 납땜+1 mm(3.5) 비움(뒷면 납땜 2.5).
    LED 뒤는 뚫어 열이 빠지게."""
    z0, z1 = LED_PLATE
    f, b = LED_BACK - HW["t"], LED_BACK                  # 기판 앞면, 뒷면 z
    w = HW["w"] / 2 + gap                                # 홈 반폭(한쪽 gap 여유)
    x0, x1 = LED_X0 - 0.3, LED_X0 + HW["l"]              # 끝막이 안쪽면, 기판 핀 쪽 끝
    p = bx(L - 17, L + 17, LED_YC - w - 1.5, -3.0, z0, z1)               # 판: 카메라 기판(y -2.5부터) 앞에서 멈춤
    p += bx(x0 - 2, x1 - 3, LED_YC - w - 1.5, LED_YC + w + 1.5, b + HW["solder"] + 1.0, z0)   # 얇은 천장: 양쪽 옆벽을 이음. 뒷면 납땜 위 1 mm 여유
    p -= cz(16, L, LED_YC, f - 2, z1 + 1)                                 # LED 뒤 통풍 구멍
    for x in LED_ANCHORS:
        p -= cz(3.4, L + x, LED_Y, z0 - 1, z1 + 1)
        p -= cz(6.2, L + x, LED_Y, f - 2, z1 - 1.3)                       # 머리 자리(바닥 1.3)
    for s_ in (-1, 1):
        y_in, y_out = LED_YC + s_ * w, LED_YC + s_ * (w + 1.5)
        p += bx(x0 - 2, x1 - 3, *sorted((y_in, y_out)), f - 1.2, z0)      # 옆벽
        y_lip = LED_YC + s_ * (w - 1.0)
        p += bx(x0, L + 7, *sorted((y_in, y_lip)), f - 1.2, f)            # 아래 턱(기판 앞면 받침)
    p += bx(x0 - 2, x0, LED_YC - w, LED_YC + w, f - 1.2, z0)             # 끝막이(구멍 쪽)
    return p


def led_space():
    return bx(L + LED_SPACE["x"][0], L + LED_SPACE["x"][1], *LED_SPACE["y"],
              H + LED_SPACE["z"][0], H + LED_SPACE["z"][1])
LENS = H - 20.0                                  # 렌즈 앞면 z
CAM_FRONT = LENS + CAM["total"] - CAM["back"] - CAM["t"]   # 보드 앞면 z
CAM_BACK = CAM_FRONT + CAM["t"]                  # 보드 뒷면 z (기둥이 닿는 면)
CAM_EDGE = L - CAM["lens_from_bottom"]           # 커넥터 쪽 모서리 x: 커넥터가 팔 쪽(-X)을 향함
# 케이블(FPC)은 커넥터에서 -X로 곧게 나와 헤드 판 아래, 손목 브래킷 뒷판 아래를 지나 팔 쪽으로 간다.


def cam_holes():
    return [(CAM_EDGE + r, CAM_Y + s * CAM["hole_dx"] / 2) for r in CAM["hole_rows"] for s in (-1, 1)]


def camera_module3():
    top = CAM_EDGE + CAM["h"]
    w = CAM["w"] / 2
    p = bx(CAM_EDGE, top, CAM_Y - w, CAM_Y + w, CAM_FRONT, CAM_BACK)
    for x, y in cam_holes():
        p -= cz(2.2, x, y, CAM_FRONT - 1, CAM_BACK + 1)
    p += bx(L - 4.45, L + 4.45, CAM_Y - 4.45, CAM_Y + 4.45, LENS, CAM_FRONT)   # 렌즈 홀더
    return p + bx(CAM_EDGE, CAM_EDGE + 5.7, CAM_Y - 8, CAM_Y + 8, CAM_BACK, CAM_BACK + CAM["back"])  # 커넥터(폭 16 가정)


def fpc_path(length=26.0):
    """커넥터에서 -X로 곧게 나가는 FPC(폭 16, 두께 0.3) 구간. 간섭 확인용."""
    z = CAM_BACK + CAM["back"] / 2
    return bx(CAM_EDGE - length, CAM_EDGE, CAM_Y - 8, CAM_Y + 8, z - 0.15, z + 0.15)

def head():
    p = bx(L - 18, L + 18, -22, 27, H - 7.5, H - 3.5)
    p += bx(L - 18, L + 18, 23, 27, H - 7.5, H + 8)
    p += bx(L - 8, L + 8, -22, -18, H - 7.5, H + 8)
    p += cy(8, L, H, -25.5, -21)
    p -= cy(2.8, L, H, -27, -17)                       # M3 축 나사
    p -= bx(L - 17, L + 17, P_FACE, 28, H - SG_SLOT / 2, H + SG_SLOT / 2)   # 피치 SG90 양날 혼 자리
    p -= cy(SG_HUB, L, H, P_FACE, 28)                                     # 혼 가운데 둥근 부분
    p -= cy(5, L, H, 22, 28)                           # 혼 중심 나사
    for x in (-12, 12):
        p -= cy(1.2, L + x, H, 22, 28)
    for x in LED_ANCHORS:                              # LED 어댑터(13번, LED 도착 후 설계) 고정 M3
        p += cz(7, L + x, LED_Y, H - 9.5, H - 7)
        p -= cz(2.8, L + x, LED_Y, H - 10, H - 2)
    for x, y in cam_holes():
        p += cz(3.6 if x < CAM_EDGE + 5 else 4.5, x, y, CAM_BACK, H - 7)   # 커넥터 쪽은 가늘게
        p -= cz(1.7, x, y, CAM_BACK - 1, H - 2)
    return p


PI_Z = H - 80


def pi_plate():
    """도브테일로 기둥에 위에서 내려 끼운다(브래킷 조립 전에). Pi는 핀에 꽂고 케이블타이로 묶는다."""
    p = bx(-30, 30, -26.5, -23.5, PI_Z - 44, PI_Z + 44)
    p += bx(-14, 14, -24, -17.8, 165, 222)
    p -= dovetail(164, 216.2, FIT_SLIDE)
    for x, z in itertools.product((-24.5, 24.5), (-39, 19)):
        p += cy(6, x, PI_Z + z, -30.5, -26) + cy(2.4, x, PI_Z + z, -33.5, -30)
    for s, z in itertools.product((-1, 1), (-20, 30)):
        p -= bx(*sorted((s * 28.2, s * 31)), -28, -22, PI_Z + z - 2, PI_Z + z + 2)
    return p


def j2_pin():
    """05 브래킷 바깥면에 M3x8 두 개로 고정되는 축 핀. 06 암이 이 핀 위에서 돌고,
    가운데 Ø7 구멍으로 드라이버를 넣어 서보 가운데 나사를 조인다."""
    p = cy(PIN_D, 0, H, -18.9, -5.2) + cy(28, 0, H, -20.8, -18.8)
    p -= cy(J2_BORE, 0, H, -21, -5)
    for x, z in PIN_SCREWS:
        p -= cy(3.4, x, H + z, -21, -18.5)
    return p


def screws(level):
    c = -MG["off"]
    if level == 0:
        s = [screw("z", c + a * MG["hole_l"] / 2, b * MG["hole_w"] / 2, J1_Z0 + J1["tab_z"] + J1["tab_t"], -1, length=8)
             for a, b in itertools.product((-1, 1), (-1, 1))]
        return s + [screw("z", x, y, 12, -1) for x, y in around(54)]
    if level == 1:
        s = [screw("z", x, y, HORN_SEAT_J1, -1, length=15) for x, y in around(MG["horn_r"], start=0)]   # J1 혼: M3x15
        s += [screw("z", x, y, 65, -1) for x, y in itertools.product((-27, 27), (-27, 27))]
        s += [screw("x", a * 17.5, y, 230, -a) for a, y in itertools.product((-1, 1), (-8, 8))]
        s += [screw("y", x, -20.8, H + z, 1, length=8) for x, z in PIN_SCREWS]     # 11 핀 고정 M3x8
        return s + [screw("y", b * MG["hole_w"] / 2, J2_TAB + MG["tab_t"], H + c + a * MG["hole_l"] / 2, -1)
                    for a, b in itertools.product((-1, 1), (-1, 1))]
    if level == 2:
        s = [screw("y", x, HORN_SEAT_J2, H + z, 1, length=15) for x, z in around(MG["horn_r"], start=0)]   # J2 혼: M3x15
        s += [screw("z", x, 0, H + 7.5, -1) for x in (88, 102)]
        s += [screw("z", -CW_X, 0, H - 19.5, 1)]
        return s + [screw("y", -CW_X, a * 17, H + 39.5, -a) for a in (-1, 1)]
    return [screw("y", L, -29, H, 1)]


def horn_mg(cyl, hole):
    p = cyl
    for x, y in around(MG["horn_r"], start=0):
        p -= hole(x, y)
    return p


# 구매한 금속 원형 혼(도면): Ø20, 판 2.5, 서보 쪽 돌출 Ø9 x 2 (전체 4.5), M3 탭 4개 간격 14, 25T 톱니 구멍
METAL_HORN = dict(d=20.0, plate=2.5, hub_d=9.0, total=4.5, pcd=14.0, teeth=25, spline_od=5.9, spline_id=5.3)


def metal_horn():
    """원점 = 혼 바깥면 중심, +Z = 바깥면 방향(서보 반대쪽), 돌출은 -Z."""
    h = METAL_HORN
    p = cz(h["d"], 0, 0, -h["plate"], 0) + cz(h["hub_d"], 0, 0, -h["total"], -h["plate"])
    for x, y in around(h["pcd"] / 2, start=0):
        p -= cz(3.0, x, y, -h["plate"] - 1, 1)
    n = h["teeth"] * 2
    pts = [((h["spline_od"] if i % 2 else h["spline_id"]) / 2 * math.cos(2 * math.pi * i / n),
            (h["spline_od"] if i % 2 else h["spline_id"]) / 2 * math.sin(2 * math.pi * i / n)) for i in range(n)]
    p -= Pos(0, 0, -h["total"] - 1) * extrude(Polygon(*pts, align=None), amount=h["total"] + 2, dir=(0, 0, 1))
    return p


def dummy_mg996r():
    """출력용 MG996R 더미(실측 기준). 원점 = 바닥 가운데 아래, 축은 (0, 0), 몸체는 -X로 치우침.
    톱니 대신 Ø5.4 구멍: 더미 혼의 축을 꽂아 손으로 돌린다."""
    c = -MG["off"]
    h = METAL_HORN
    hub_bottom = J1["horn_face"] - h["total"]                  # 혼 돌출 아랫면 높이(바닥 기준)
    s = bx(c - MG["l"] / 2, c + MG["l"] / 2, -MG["w"] / 2, MG["w"] / 2, 0, J1["top"])
    s += bx(c - MG["tab_l"] / 2, c + MG["tab_l"] / 2, -MG["w"] / 2, MG["w"] / 2,
            J1["tab_z"], J1["tab_z"] + J1["tab_t"])
    s += bx(c - MG["l"] / 2 - 0.8, c + MG["l"] / 2 + 0.8, -MG["w"] / 2 - 0.8, MG["w"] / 2 + 0.8,
            J1["tab_z"] + J1["tab_t"], J1["tab_z"] + J1["tab_t"] + 1)   # 귀 위 1 mm 경사(돌기) 자리
    for a, b in itertools.product((-1, 1), (-1, 1)):
        s -= cz(4.4, c + a * MG["hole_l"] / 2, b * MG["hole_w"] / 2, J1["tab_z"] - 1, J1["tab_z"] + 4)
    s += cable_stub(c, 0)
    s += cz(h["hub_d"] + 3, 0, 0, J1["top"] - 0.5, hub_bottom)           # 축 둘레 돌출
    return s - cz(5.4, 0, 0, hub_bottom - 6, hub_bottom + 1)


def dummy_horn():
    """출력용 더미 혼: 금속 혼과 같은 바깥 모양, 가운데는 톱니 대신 Ø5 축. 원점 = 바깥면 중심, 축은 -Z."""
    h = METAL_HORN
    p = cz(h["d"], 0, 0, -h["plate"], 0) + cz(h["hub_d"], 0, 0, -h["total"], -h["plate"])
    p += cz(5.0, 0, 0, -h["total"] - 5, -h["total"])
    for x, y in around(h["pcd"] / 2, start=0):
        p -= cz(2.8, x, y, -h["plate"] - 1, 1)                  # PLA라 M3 자가체결 구멍
    return p


def dummy_mg996r_with_horn():
    """출력용 MG996R 더미 + 금속 혼 일체형(실측 + 혼 도면). 원점 = 서보 바닥, 축 = Z, 혼 바깥면 z = horn_face.
    혼 M3 구멍은 PLA 자가체결용 Ø2.8."""
    c = -MG["off"]
    h = METAL_HORN
    face = J1["horn_face"]
    s = bx(c - MG["l"] / 2, c + MG["l"] / 2, -MG["w"] / 2, MG["w"] / 2, 0, J1["top"])
    s += bx(c - MG["tab_l"] / 2, c + MG["tab_l"] / 2, -MG["w"] / 2, MG["w"] / 2,
            J1["tab_z"], J1["tab_z"] + J1["tab_t"])
    s += bx(c - MG["l"] / 2 - 0.8, c + MG["l"] / 2 + 0.8, -MG["w"] / 2 - 0.8, MG["w"] / 2 + 0.8,
            J1["tab_z"] + J1["tab_t"], J1["tab_z"] + J1["tab_t"] + 1)   # 귀 위 1 mm 경사(돌기)
    for a, b in itertools.product((-1, 1), (-1, 1)):
        s -= cz(4.4, c + a * MG["hole_l"] / 2, b * MG["hole_w"] / 2, J1["tab_z"] - 1, J1["tab_z"] + 4)
    s += cable_stub(c, 0)
    s += cz(h["hub_d"], 0, 0, J1["top"] - 0.5, face - h["plate"])     # 축 둘레 + 혼 돌출
    s += cz(h["d"], 0, 0, face - h["plate"], face)                    # 혼 판
    for x, y in around(h["pcd"] / 2, start=0):
        s -= cz(2.8, x, y, face - h["plate"] - 1, face + 1)
    return s - cz(3.0, 0, 0, face - 3, face + 1)                     # 가운데 나사 자리(표시용)


# 이름: (함수, 소속, 출력 여부)
PARTS = {
    "01_base": (base, 0, True), "02_j1_housing": (j1_housing, 0, True),
    "03_turntable": (turntable, 1, True), "04_mast": (mast, 1, True),
    "05_j2_bracket": (j2_bracket, 1, True), "06_arm_main": (arm_main, 2, True),
    "07_arm_wrist": (arm_wrist, 2, True), "08_counterweight_holder": (counterweight_holder, 2, True),
    "09_head": (head, 4, True), "12_wrist_bracket": (wrist_bracket, 3, True), "10_pi_plate": (pi_plate, 1, True),
    "ref_mg996r_j1": (mg996r_j1, 0, False),
    "ref_horn_j1": (lambda: Pos(0, 0, J1_HORN_TOP) * metal_horn(), 1, False),
    "ref_slide_ring": (lambda: cz(92, 0, 0, 51, 52) - cz(60, 0, 0, 50, 53), 1, False),
    "ref_mg996r_j2": (mg996r_j2, 1, False),
    "ref_horn_j2": (lambda: Pos(0, J2_FACE, H) * Rot(90, 0, 0) * metal_horn(), 2, False),
    "11_j2_pin": (j2_pin, 1, True),
    "ref_sg90": (sg90, 2, False), "ref_sg90_pitch": (sg90_pitch, 3, False),
    "ref_camera_module3": (camera_module3, 4, False),
    "13_led_adapter": (led_adapter, 4, True),
    "ref_hw269": (hw269, 4, False),
    "ref_raspberry_pi": (lambda: bx(-28, 28, -48, -30.5, PI_Z - 42.5, PI_Z + 42.5)
                         - cy(2.7, 24.5, PI_Z - 39, -49, -30) - cy(2.7, -24.5, PI_Z - 39, -49, -30)
                         - cy(2.7, 24.5, PI_Z + 19, -49, -30) - cy(2.7, -24.5, PI_Z + 19, -49, -30), 1, False),
    "ref_coins_500won": (coins, 2, False),
    **{f"ref_m3x12_level{k}": ((lambda k=k: screws(k)), k if k < 3 else 3, False) for k in range(4)},
}


def solid_of(obj):
    if isinstance(obj, list):
        return Compound(children=[o for o in obj])
    solids = obj.solids()
    return solids[0] if len(solids) == 1 else Compound(children=list(solids))


def pose(shape, level, q1, q2, q3, q4=0):
    if level >= 4:
        shape = shape.rotate(Axis((L, 0, H), (0, -1, 0)), q4)
    if level >= 3:
        shape = shape.rotate(Axis((L, 0, H), (1, 0, 0)), q3)
    if level >= 2:
        shape = shape.rotate(Axis((0, 0, H), (0, -1, 0)), q2)
    if level >= 1:
        shape = shape.rotate(Axis.Z, q1)
    return shape


def boxes_apart(a, b):
    p, q = a.bounding_box(), b.bounding_box()
    return any(getattr(p.max, k) <= getattr(q.min, k) or getattr(q.max, k) <= getattr(p.min, k)
               for k in "XYZ")


def overlap(a, b):
    """겹친 부피(mm^3)."""
    if boxes_apart(a, b):
        return 0.0
    common = a.intersect(b)
    if common is None:
        return 0.0
    items = common if isinstance(common, (list, tuple)) else [common]
    return sum(getattr(i, "volume", 0.0) or 0.0 for i in items)


def check_interference(shapes):
    names = list(shapes)
    found = {}

    def test(q, only_moving):
        posed = {n: pose(shapes[n], PARTS[n][1], *q) for n in names}
        for a, b in itertools.combinations(names, 2):
            if only_moving and PARTS[a][1] == PARTS[b][1]:
                continue
            v = overlap(posed[a], posed[b])
            if v > 0.5:
                found.setdefault((a, b), []).append((q, round(v, 1)))

    test((0, 0, 0), False)
    for q1 in (-90, -45, 45, 90):
        test((q1, 0, 0), True)
    for q2 in (-30, -15, 15, 30, 45):
        test((0, q2, 0, 0), True)
    for q2, q3, q4 in itertools.product((-30, 0, 45), (-60, -30, 0, 30, 60), (-60, -30, 0, 30, 60)):
        test((0, q2, q3, q4), True)
    return found


ORIGIN = {0: (0, 0, 0), 1: (0, 0, 0), 2: (0, 0, H), 3: (L, 0, H), 4: (L, 0, H)}
BODY = {1: "yaw_body", 2: "arm_body", 3: "wrist_body", 4: "head_body"}
REF_G = {"ref_mg996r_j1": 55, "ref_mg996r_j2": 55, "ref_sg90": 9, "ref_sg90_pitch": 9, "ref_camera_module3": 4, "ref_hw269": 4,
         "ref_raspberry_pi": 50, "ref_horn_j1": 2, "ref_horn_j2": 2, "ref_slide_ring": 6}


def part_mass(name, shape):
    if name == "ref_coins_500won":
        return COIN_N * COIN_G
    if name.startswith("ref_m3x12"):
        return shape.volume * 7.85e-3
    return REF_G.get(name, shape.volume * PLA)


def save_stl(shape, path, tolerance):
    """export_stl은 한글 경로에서 조용히 실패하므로 임시 폴더에 쓴 뒤 옮기고 확인한다."""
    with tempfile.TemporaryDirectory() as tmp:
        part = Path(tmp) / "part.stl"
        export_stl(shape, str(part), tolerance=tolerance)
        shutil.move(part, path)
    if path.stat().st_size < 200:
        raise RuntimeError(f"STL 저장 실패: {path}")


def export_sim(shapes):
    """시뮬레이션용 메시와 CAD 질량/무게중심/관성."""
    (OUT / "mesh").mkdir(exist_ok=True)
    data = {"bodies": {}, "parts": {}}
    for name, s in shapes.items():
        save_stl(s, OUT / "mesh" / f"{name}.stl", 0.1)
        data["parts"][name] = {"level": PARTS[name][1], "printed": PARTS[name][2],
                               "mass_g": round(part_mass(name, s), 2)}
    for level, body in BODY.items():
        items = []
        for name, s in shapes.items():
            if PARTS[name][1] == level:
                rho = part_mass(name, s) / s.volume
                for x in s.solids():
                    c = x.center()
                    items.append((x.volume * rho, (c.X, c.Y, c.Z), x.matrix_of_inertia, rho))
        m = sum(i[0] for i in items)
        com = [sum(i[0] * i[1][k] for i in items) / m for k in range(3)]
        I = [[0.0] * 3 for _ in range(3)]
        for mi, c, mat, rho in items:
            d = [c[k] - com[k] for k in range(3)]
            dd = sum(v * v for v in d)
            for a in range(3):
                for b in range(3):
                    I[a][b] += mat[a][b] * rho + mi * ((dd if a == b else 0) - d[a] * d[b])
        data["bodies"][body] = {
            "mass": m / 1e3, "com": [(com[k] - ORIGIN[level][k]) / 1e3 for k in range(3)],
            "fullinertia": [I[a][b] * 1e-9 for a, b in ((0, 0), (1, 1), (2, 2), (0, 1), (0, 2), (1, 2))]}
    (OUT / "cad_sim.json").write_text(json.dumps(data, indent=1), encoding="utf-8")


def quick_check():
    """헤드/카메라/FPC만 빠르게 검사(전체 검사는 약 10분)."""
    S = {n: solid_of(f()) for n, (f, l, p) in PARTS.items()}
    S["fpc"] = solid_of(fpc_path())
    hits = {}
    for q3, q4 in itertools.product((-60, -30, 0, 30, 60), (-60, -30, 0, 30, 60)):
        for a in ("09_head", "ref_camera_module3", "fpc", "13_led_adapter", "ref_hw269"):
            pa = pose(S[a], 4, 0, 0, q3, q4)
            for b, s in S.items():
                if b == a or PARTS.get(b, (0, 4))[1] == 4:
                    continue
                v = overlap(pa, pose(s, PARTS[b][1], 0, 0, q3, q4) if PARTS[b][1] >= 3 else s)
                if v > 0.5:
                    hits.setdefault((a, b), []).append((q3, q4, round(v, 1)))
    for a, b in (("09_head", "ref_camera_module3"), ("09_head", "fpc"), ("ref_camera_module3", "fpc"),
                 ("13_led_adapter", "09_head"), ("13_led_adapter", "ref_camera_module3"), ("13_led_adapter", "fpc"),
                 ("ref_hw269", "09_head"), ("ref_hw269", "ref_camera_module3"), ("ref_hw269", "fpc"), ("ref_hw269", "13_led_adapter")):
        v = overlap(S[a], S[b])
        if v > (40 if "fpc" in (a, b) and a == "ref_camera_module3" else 0.5):
            hits.setdefault((a, b), []).append(("중립", round(v, 1)))
    gap = min(S["fpc"].distance_to(S[k]) for k in ("12_wrist_bracket", "09_head"))
    return hits, round(gap, 2)


def main():
    (OUT / "step").mkdir(parents=True, exist_ok=True)
    (OUT / "stl").mkdir(exist_ok=True)
    cfg = load_config()
    assert cfg["front_link_mm"] == L and cfg["shoulder_height_mm"] == H and cfg["mast_tilt_deg"] == 0, \
        "이 CAD는 링크 230, 높이 280, 수직 기둥 전용입니다."
    shapes, rows = {}, []
    print("파트 | 유효 | 솔리드 | 크기 mm | 부피 cm3 | 속 찬 PLA g | STEP 재읽기")
    for name, (fn, level, printed) in PARTS.items():
        s = solid_of(fn())
        s.label = name
        shapes[name] = s
        size = s.bounding_box().size
        dims = (size.X, size.Y, size.Z)
        path = OUT / "step" / f"{name}.step"
        export_step(s, str(path))
        same = abs(import_step(str(path)).volume - s.volume) < 1e-3 * s.volume
        n = len(s.solids())
        if printed:
            save_stl(s, OUT / "stl" / f"{name}.stl", 0.05)
        fits = all(d <= lim for d, lim in zip(dims, PRINT_LIMIT))
        rows.append({"part": name, "printed": printed, "valid": s.is_valid, "solids": n,
                     "x": round(dims[0], 1), "y": round(dims[1], 1), "z": round(dims[2], 1),
                     "volume_cm3": round(s.volume / 1000, 2),
                     "solid_pla_g": round(s.volume * PLA, 1) if printed else "",
                     "fits_236": fits, "step_ok": same, "com_x": round(s.center().X, 2),
                     "com_z": round(s.center().Z, 2), "level": level})
        r = rows[-1]
        print(name, r["valid"], n, (r["x"], r["y"], r["z"]), r["volume_cm3"], r["solid_pla_g"], same,
              "" if fits or not printed else "<- 출력 크기 초과", sep=" | ")
    with (OUT / "parts_report.csv").open("w", newline="", encoding="utf-8-sig") as f:
        w = csv.DictWriter(f, rows[0].keys())
        w.writeheader()
        w.writerows(rows)
    asm = Compound(label="adaptive_lamp", children=[s for s in shapes.values()])
    export_step(asm, str(OUT / "lamp_assembly.step"))
    export_sim(shapes)
    if "--quick" in sys.argv:
        hits, gap = quick_check()
        print("빠른 검사(헤드/카메라/FPC) 간섭:", hits or "없음", "| FPC 최소 간격 mm:", gap)
        return
    print("조립 STEP 저장. 간섭 검사 중...")
    found = check_interference(shapes)
    for (a, b), hits in found.items():
        print("간섭", a, b, f"{len(hits)}자세, 최대 {max(v for _, v in hits)} mm3, 예: {hits[0]}")
    print("간섭 쌍:", len(found))


if __name__ == "__main__":
    main()
