"""config.json -> MJCF(lamp.xml) 생성. 표준 라이브러리만 사용.

직접 실행하면 lamp.xml을 다시 만든다:  python lamp_model.py
이 파일 안의 길이는 mm, 질량은 g이고 출력할 때 m, kg으로 바꾼다.
"""
import json
import math
from pathlib import Path

HERE = Path(__file__).resolve().parent

# 배치 상수(mm). 명세에 없어 임의로 정한 값은 README의 "가정"에 적었다.
BASE_T = 8
MOTOR_H = 43
TABLE_Z0 = BASE_T + MOTOR_H + 1     # 턴테이블 아랫면: J1 모터 위로 1 mm 간격
MAST_Z0 = TABLE_Z0 + 8
PI_CONNECTOR_DROP = 65
WRIST = 77                          # 롤 손목: J3(LED) 위치에서 마운트 뒷면까지
SG90_BACK = 49.65                   # SG90 중심이 LED보다 뒤로 물러난 거리


DISTAL_KEYS = ("j3_motor_g", "camera_g", "led_g", "head_g")


def load_config(path=HERE / "config.json"):
    return json.loads(Path(path).read_text(encoding="utf-8"))


def mm(*values):
    return " ".join(f"{v / 1000:.6g}" for v in values)


def box(name, center, size, mass=0.0, rgba="0.75 0.77 0.8 1", extra=""):
    half = [s / 2 for s in size]
    return (f'<geom name="{name}" type="box" pos="{mm(*center)}" size="{mm(*half)}" '
            f'mass="{mass / 1000:.6g}" rgba="{rgba}" {extra}/>')


def shoulder_x(cfg):
    """J2 축의 전후 위치(mm). 기둥이 수직이면 0."""
    return (cfg["shoulder_height_mm"] - MAST_Z0) * math.tan(math.radians(cfg.get("mast_tilt_deg", 0)))


def build_xml(cfg):
    H, L, R = (cfg[k] for k in ("shoulder_height_mm", "front_link_mm", "rear_link_mm"))
    drop = cfg["mast_drop_mm"]         # 마스트 윗면이 J2 축보다 얼마나 낮은지
    front_m = cfg["front_link_g"]
    mast_top = H - drop
    mast_h = mast_top - MAST_Z0
    # 기둥 기울기(+면 앞쪽 +X). 발은 J1 축 위에 두고 J2 높이 H는 유지한다.
    tilt = cfg.get("mast_tilt_deg", 0)
    tan = math.tan(math.radians(tilt))
    sx = shoulder_x(cfg)
    pi_x = (H - PI_CONNECTOR_DROP - MAST_Z0) * tan
    lean = f'euler="0 {tilt} 0"' if tilt else ""
    mast_len = mast_h / math.cos(math.radians(tilt))
    mast_m = cfg["mast_mass_g"] * mast_len / mast_h

    # 앞 링크 질량을 보와 손목 마운트로 나누되 전체 COM이 L/2가 되게 한다.
    beam = L - WRIST
    mount_x = L - 61
    mount_m = front_m * (L / 2 - beam / 2) / (mount_x - beam / 2)
    beam_m = front_m - mount_m

    motor3_m, cam_m, led_m, head_m = (cfg[k] for k in DISTAL_KEYS)
    if cam_m <= 0:
        raise ValueError("회전하는 헤드에 질량이 필요하므로 camera_g는 0보다 커야 합니다.")

    cw = cfg["counterweight_g"]
    cw_x = cfg["counterweight_offset_mm"]
    cw_geom = box("counterweight", (-cw_x, 0, 14), (40, 34, 58), cw, "0.3 0.32 0.36 1")
    cw_geom = cw_geom if cw > 0 else ""

    def joint(i, axis):
        lo, hi = cfg["joint_range_deg"][i]
        return (f'<joint name="J{i+1}" type="hinge" axis="{axis}" range="{lo} {hi}" '
                f'armature="{cfg["armature"][i]}" damping="{cfg["joint_damping"][i]}" '
                f'frictionloss="{cfg["frictionloss"][i]}"/>')

    def actuator(i):
        lo, hi = (v * 3.141592653589793 / 180 for v in cfg["joint_range_deg"][i])
        cap = cfg["torque_cap_Nm"][i]
        return (f'<position name="A{i+1}" joint="J{i+1}" kp="{cfg["kp"][i]}" kv="{cfg["kv"][i]}" '
                f'ctrllimited="true" ctrlrange="{lo:.6f} {hi:.6f}" '
                f'forcelimited="true" forcerange="-{cap} {cap}"/>')

    wx, wy = cfg["workpiece_xy_mm"]
    # 사용자가 움직이는 손(mocap: 물리 영향 없이 위치를 직접 정함). 손바닥이 아래, 손가락이 +X.
    hx, hy, hz = cfg["hand_start_mm"]
    skin = 'rgba="0.93 0.74 0.62 1" contype="0" conaffinity="0" mass="0"'
    fingers = "".join(
        f'<geom name="hand_finger{i}" type="capsule" fromto="{mm(40, y, 0, 40 + n, y, -4)}" size="{mm(8)}" {skin}/>'
        for i, (y, n) in enumerate(((-27, 58), (-9, 70), (9, 66), (27, 52))))
    hand = f"""<body name="hand" mocap="true" pos="{mm(hx, hy, hz)}" euler="0 0 {cfg.get('hand_start_yaw_deg', 0)}">
      <geom name="hand_palm" type="ellipsoid" size="{mm(45, 40, 12)}" {skin}/>
      {fingers}
      <geom name="hand_thumb" type="capsule" fromto="{mm(10, 38, -2, 40, 62, -6)}" size="{mm(9)}" {skin}/>
      <geom name="hand_wrist" type="capsule" fromto="{mm(-40, 0, 2, -110, 0, 20)}" size="{mm(22)}" {skin}/>
    </body>""" if cfg["show_hand"] else ""

    black = "0.12 0.13 0.15 1"
    return f"""<!-- lamp_model.py가 생성한 파일. 직접 고치지 말고 config.json을 수정할 것. -->
<mujoco model="adaptive_task_light">
  <compiler angle="degree" autolimits="true"/>
  <!-- filterparent 해제: 부모-자식 간 충돌(무게추-마스트 등)도 검사 -->
  <option timestep="0.002" gravity="0 0 -9.81" integrator="implicitfast">
    <flag filterparent="disable"/>
  </option>
  <statistic center="0.1 0 0.18" extent="0.6"/>
  <visual>
    <headlight ambient="0.25 0.25 0.25" diffuse="0.2 0.2 0.2" specular="0 0 0"/>
    <global offwidth="640" offheight="480"/>
    <map znear="0.005"/>
  </visual>
  <worldbody>
    <geom name="desk" type="plane" size="0.8 0.8 0.05" rgba="0.6 0.5 0.4 1"/>
    {box("workpiece", (wx, wy, 10), (50, 50, 20), 0, "0.2 0.5 0.8 1")}
    {hand}
    <body name="fixed_base">
      {box("base", (0, 0, BASE_T / 2), (180, 160, BASE_T), 150)}
      {box("J1_motor", (0, 0, BASE_T + MOTOR_H / 2), (41, 20, MOTOR_H), 55, black)}
    </body>
    <body name="yaw_body">
      {joint(0, "0 0 1")}
      <geom name="turntable" type="cylinder" pos="{mm(0, 0, TABLE_Z0 + 4)}" size="{mm(50, 4)}" mass="0.04" rgba="0.5 0.55 0.6 1"/>
      {box("mast", (mast_h / 2 * tan, 0, MAST_Z0 + mast_h / 2), (35, 35, mast_len), mast_m, extra=lean)}
      {box("J2_bracket_L", (sx, 15, H + (15 - drop) / 2), (35, 5, 15 + drop), 12.5)}
      {box("J2_bracket_R", (sx, -15, H + (15 - drop) / 2), (35, 5, 15 + drop), 12.5)}
      {box("J2_motor", (sx, 39.5, H), (41, 43, 20), 55, black)}
      {box("raspberry_pi", (pi_x, -31.5, H - PI_CONNECTOR_DROP), (56, 20, 85), 50, "0.1 0.5 0.25 1", lean)}
      <site name="pi_connector" pos="{mm(pi_x, -31.5, H - PI_CONNECTOR_DROP)}" size="0.003"/>
      <body name="arm_body" pos="{mm(sx, 0, H)}">
        {joint(1, "0 -1 0")}
        {box("front_link", (beam / 2, 0, 0), (beam, 20, 15), beam_m)}
        {box("wrist_mount", (mount_x, 0, -5.5), (32, 22, 37), mount_m)}
        {box("rear_link", (-R / 2, 0, 0), (R, 20, 15), 10)}
        {cw_geom}
        {box("J3_motor", (L - SG90_BACK, 0, -5.4), (22.7, 12.2, 22.7), motor3_m, black)}
        <site name="shoulder" size="0.003"/>
        <body name="wrist_body" pos="{mm(L, 0, 0)}">
          {joint(2, "1 0 0")}
          {box("wrist_plate", (-31, 3.8, 0), (4, 65.6, 19))}
          {box("wrist_cheek_L", (-10, 35.1, 0), (46, 3, 19), cfg["wrist_bracket_g"] / 2)}
          {box("wrist_cheek_R", (-13, -27.5, 0), (40, 3, 19), cfg["wrist_bracket_g"] / 2)}
          {box("J4_motor", (-5.4, 43.65, 0), (22.7, 22.7, 12.2), cfg["j4_motor_g"], black)}
          <body name="head_body">
            {joint(3, "0 -1 0")}
            {box("head", (0, 2.5, -5.5), (36, 41, 4), head_m, "0.9 0.9 0.85 1")}
            {box("head_ear_L", (0, 25, 0.25), (36, 4, 15.5))}
            {box("head_ear_R", (0, -20, 0.25), (16, 4, 15.5))}
            <geom name="led" type="cylinder" pos="{mm(0, -10, -18.5)}" size="{mm(7, 1)}" mass="{led_m / 1000}" rgba="1 0.95 0.5 1"/>
            {box("camera_housing", (-2.47, 10, -14.35), (23.9, 25, 11.3), cam_m, black)}
            <site name="head_pivot" size="0.003"/>
            <site name="emitter" pos="{mm(0, -10, -20)}" size="0.003" rgba="1 1 0 1"/>
            <site name="camera_site" pos="{mm(0, 10, -20)}" size="0.003" rgba="1 0 0 1"/>
            <light name="led_light" mode="fixed" pos="{mm(0, -10, -20)}" dir="0 0 -1" cutoff="{cfg["led_half_angle_deg"]}" exponent="5" castshadow="true" attenuation="1 0 0" diffuse="0.9 0.88 0.8" specular="0.1 0.1 0.1"/>
            <camera name="head_camera" pos="{mm(0, 10, -20)}" xyaxes="0 -1 0 1 0 0" fovy="{cfg["camera_fovy_deg"]}"/>
          </body>
        </body>
      </body>
    </body>
  </worldbody>
  <actuator>
    {actuator(0)}
    {actuator(1)}
    {actuator(2)}
    {actuator(3)}
  </actuator>
</mujoco>
"""


def analytic_j2_torque(cfg):
    """암 수평일 때 중력 정적 토크(N·m). 명세 3절 식."""
    L, R = cfg["front_link_mm"] / 1000, cfg["rear_link_mm"] / 1000
    moment = ((cfg["camera_g"] + cfg["led_g"] + cfg["head_g"]) * L + cfg["j3_motor_g"] * (L - SG90_BACK / 1000)
              + cfg["j4_motor_g"] * (L - 0.0054) + cfg["wrist_bracket_g"] * (L - 0.0115)
              + cfg["front_link_g"] * L / 2 - 10 * R / 2
              - cfg["counterweight_g"] * cfg["counterweight_offset_mm"] / 1000)
    return 9.81 * moment / 1000


if __name__ == "__main__":
    out = HERE / "lamp.xml"
    out.write_text(build_xml(load_config()), encoding="utf-8")
    print("생성:", out)
