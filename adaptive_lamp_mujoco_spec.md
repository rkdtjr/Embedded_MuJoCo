# Adaptive task light — Hardware specification / MuJoCo implementation brief

## 0. Task
Implement an initial MuJoCo model (MJCF + Python viewer/controller) of a motorized desk lamp with an LED and a co-located RGB camera on the moving head. The goal is to inspect mechanical reach, joint motion, head orientation, interference, approximate torque and cable-routing feasibility before physical fabrication. Do not develop the AI model or optimize the shadow-avoidance algorithm yet. Use primitive geometries; no external CAD meshes are required for v0.

Status: the mechanism below is a baseline concept, not a frozen CAD design. An existing printable robot-arm assembly may replace it later; keep the model parameterized. No particular downloadable CAD model has been selected.

## 1. Hardware architecture
- Raspberry Pi for on-device vision inference (MediaPipe hand landmarks) and high-level control.
- Optional Arduino/PWM driver for servo actuation; not needed in MuJoCo.
- J1: base yaw (MG996R class servo).
- J2: main arm pitch (MG996R class servo), with counterweight on the opposite end of the SAME rigid link.
- J3: head pitch (SG90 class servo), independent of J2.
- LED + RGB camera rigidly attached to the head; the camera moves together with the LED.
- Camera cable physical length: 500 mm (given constraint). Mount Raspberry Pi on the rotating upper mast near J2, not on the stationary base. Camera cable type/model and connector dimensions are not yet specified.
- Frame: 3D-printed PLA/PLA+ concept; metal shafts, bearings and fasteners at load-bearing joints. Model the mechanism as rigid bodies for now.

## 2. Coordinate system and hierarchy
SI units in MJCF: m, kg, s, rad, N, N·m. Tables below use mm, g, deg for readability; convert at model generation.
- World +Z up; desk surface z=0; base origin x=y=0.
- World +X is forward (nominal arm extension), +Y left in the neutral configuration.
- q1=q2=q3=0: mast vertical, arm horizontal along +X, LED and camera looking vertically down (-Z).
- Positive J1 rotates +X toward +Y. J2 positive raises the forward link. J3 positive tilts the optical axis toward local +X relative to the main arm. J2 and J3 can both use local axis (0,-1,0); confirm signs using the viewer.

Body tree:
```
world / desk
└── fixed_base
    └── yaw_body [J1, axis +Z]
        ├── turntable
        ├── mast
        ├── Raspberry Pi proxy (rotates with yaw)
        └── arm_body [J2, local axis -Y, pivot z=280 mm]
            ├── front_link (+X, 250 mm)
            ├── rear_link (-X, 80 mm)
            ├── adjustable_counterweight
            └── head_body [J3, local axis -Y, pivot x=250 mm]
                ├── LED housing + emitter site
                └── camera housing + camera site / MuJoCo camera
```
Place J1 at the base turntable center. Define the shoulder axis at z=280 mm measured from the desk, not 280 mm above the turntable. Do not add independent head yaw or a second arm link in v0. The camera is NOT fixed in the environment (earlier concepts used a fixed camera, but the current baseline uses a moving head camera).

## 3. Preliminary geometry and mass
All dimensions except the 500 mm camera cable are design proposals, not measurements. Proxy dimensions may be adjusted to avoid overlaps and to accommodate hardware later.

| Part | Geometry / dimensions (mm) | Mass (g) | Placement / note |
|---|---|---:|---|
| Fixed base | 180 × 160 × 8 | 100–200* | bottom at z=0; anchored to desk in simulation |
| Turntable | diameter 100 × 8 | 40* | above base |
| Mast | 35 × 35 outer section, wall 2.4 | 100–130* | length chosen to put J2 at z=280 |
| J1 motor | approx. 41 × 20 × 43 | 55* | fixed to stationary base; motor output drives yaw |
| J2 motor | approx. 41 × 20 × 43 | 55* | fixed to yaw/mast body, near shoulder axis |
| J2 bracket | approx. 65 × 50 × 45 | 25* | attach to mast; use separate geometry for bracket if needed |
| Front link | 250 × 20 × 15, hollow wall 1.6 | 32* | from J2 to J3 pivot |
| Rear link | 80 × 20 × 15, hollow wall 1.6 | 10* | behind J2, same rigid body as front link |
| Counterweight | holder approx. 40 × 40 × 30 | 180 nominal* | COM at x=-80 mm; adjustable 0–220 g total incl. holder, COM offset adjustable |
| J3 motor | approx. 23 × 12 × 29 | 9* | mount on arm near J3; do not double-count if using lumped head-end mass |
| Head housing | approx. 60 × 40 × 15 | included below | dimensions may grow for camera mount |
| LED + camera + head + J3 motor | combined distal mass | 50 nominal* | lumped estimate near x=250 mm; vary 40–80 g |
| Raspberry Pi proxy | approx. 85 × 56 × 20 | 50* | on yawing mast near upper end; connector 50–80 mm below J2 initially |

* Estimated/proxy values. Use lumped distal mass of 50 g OR explicit motor/head/camera masses totaling 50 g, never both. In a more detailed model, J3 motor housing is attached to arm_body and the head housing rotates with J3. Collision geometry and inertial properties must not double-count the same plastic wall volume. If using solid box proxy geometry, set mass explicitly (not PLA density for the full volume).

Counterweight calculation (arm horizontal, distal COM at 250 mm; motor/bracket mass centered at J2 neglected):
```
M_g = g * (0.050*0.250 + 0.032*0.125 - 0.010*0.040 - m_cw*0.080)
```
For m_cw=0.180 kg, residual torque ≈ 0.0167 N·m (0.17 kgf·cm); theoretical zero residual at m_cw≈0.201 kg under these assumptions. This is only a static pitch balance estimate, not a dynamic motor capability or a structural safety verification. Update after actual CAD mass/COM measurements. Counterweight increases inertia even when static torque falls.

## 4. Joints, actuation and collision
| Joint | Type | Initial usable range | Neutral | Function |
|---|---|---|---|---|
| J1 | hinge | -90 to +90 deg | 0 | horizontal sweep |
| J2 | hinge | -30 to +45 deg | 0 | head height/reach |
| J3 | hinge | -60 to +60 deg | 0 | head optical direction |

These are provisional mechanical/software limits, not confirmed servo limits. Enforce joint limits and actuator control limits; check head/arm/base/mast/desk collisions throughout the range and revise as needed. With a short head and rear link, neighboring housings may intentionally meet at joints; exclude only intended adjacent contacts, not all self-collisions.
- Use position actuators with finite torque limits and tunable gains/damping, not ideal instantaneous angle changes. Suggested initial simulation torque caps: J1/J2 ±0.35 N·m, J3 ±0.06 N·m. These are conservative trial parameters, not measured rated continuous torques; do not infer stall/thermal performance from them.
- Suggested initial commanded speed limit: 45 deg/s, with interpolation/rate limiting; allow configuration. No PID/AI optimization is required in v0.
- Gravity: (0,0,-9.81) m/s². Suggested timestep 0.002 s; controller updates 20–50 Hz. Tune gains and damping to avoid unrealistic oscillation.
- Base is fixed to world for v0. This does not test tipping of a real free-standing base.

## 5. Forward kinematics / work range
Ignoring housing offsets, with angles defined as above and shoulder height H=0.280 m, front length L=0.250 m:
```
x_head = L*cos(q2)*cos(q1)
y_head = L*cos(q2)*sin(q1)
z_head = H + L*sin(q2)
```
Neutral head pivot: (250, 0, 280) mm. Ideal pivot height range ≈155–457 mm, horizontal radial reach ≈177–250 mm for the proposed pitch limits. These are pivot positions before optical offset and collision checks, not an arbitrary XY workspace.
- J3 changes orientation, not the ideal head pivot position. Its optical axis lies in the radial vertical plane (no independent lateral head tilt/yaw). Not every head location can illuminate an arbitrary desk target exactly; report angular error rather than claiming unconstrained aiming or adding a DOF silently.
- For manual aiming, use the actual emitter site and optical axis computed by MuJoCo, not only the pivot formula. Clip requested q3 to its feasible range. If later required, a separate J4 head yaw/tilt can be considered but is out of scope for this baseline.

## 6. LED and head camera
- Define emitter site and camera site on head_body; both point approximately along local -Z at neutral. MuJoCo camera looks down its local -Z axis; verify orientation in the rendered view.
- Suggested initial positions relative to J3 pivot (mm): LED (0,0,-20); camera (0,+20,-20). 20 mm baseline is a placeholder. Keep both optical axes parallel initially. Model actual bracket geometry once camera dimensions are known.
- Use a body-attached spotlight at the LED site with direction (0,0,-1) in the head frame, shadow casting enabled where supported. Initial cone half-angle ~35 deg (verify renderer parameter convention), tunable intensity and attenuation. Use weak ambient lighting so the spot is visible.
- Camera initial fovy 60 deg (vertical field of view), 640×480 render, adjustable. Show camera view and world view. This FOV is a placeholder, not the real camera calibration.
- Camera viewpoint and LED viewpoint are offset; occlusion in the camera image is only a proxy for actual light occlusion. MuJoCo rendering is qualitative, not a calibrated photometric simulator; do not claim lux or validated shadow reduction from it.

## 7. Camera cable routing (500 mm constraint)
Cable is routed from the upper rotating mast/Pi -> J2 -> along the front link -> J3 -> camera. Estimated neutral routing budget (not a measured harness):
| Segment | Length (mm) |
|---|---:|
| Pi connector to shoulder region | 80 |
| Shoulder bend/service loop | 45 |
| Shoulder to head along link | 250 |
| Head joint service loop | 45 |
| Head to camera connector | 30 |
| Total | 450 |
| Remaining from 500 mm | 50 |
Pi should rotate with J1 to avoid winding the camera cable at the base; separately route power/control wires through a limited-yaw service loop. No claim of unlimited rotation. Avoid tension, pinch points, sharp repeated folds and contact with hot LED parts. A 500 mm cable is plausible for this route but feasibility depends on connector orientation, bend radius and moving-joint slack.
For v0 do not implement flexible cable dynamics. Optional: visualize approximate waypoints/segments and report required routing length at each tested configuration. A straight-line endpoint distance is NOT sufficient to validate cable reach. No actual bend radius or cable fatigue specification has been provided.

## 8. Test environment and deliverables
- Desk plane; optional target workpiece (e.g. 50×50×20 mm box at x=220 mm, y=0, adjustable) and simple hand-shaped occluder proxies ONLY for checking the camera/light direction. No real hand tracking in v0.
- Manual sliders or keyboard control for q1/q2/q3, home/reset, current head position and optical direction display; preferably native MuJoCo viewer plus a simple control interface.
- Sample yaw -90/-45/0/45/90 deg, pitch -30/0/45 deg, head pitch -60/0/60 deg; check limits, collisions, steady-state joint errors and torque demand. Also check a slow continuous sweep, not just endpoints. Visualize reachable head positions if helpful. Flag collisions/unreachable targets, do not silently reposition hardware.
- Log q, q_target, actuator torque, head position, camera/LED axes and contact status; optional cable-length estimate. Compare static J2 torque with analytical estimate at neutral.
- Deliver files: `lamp.xml` (or generated MJCF), `run_lamp.py`, `README.md` (setup, execution, controls, assumptions); optional config file for parameters and simple sweep report. Keep dependencies minimal (`mujoco`, `numpy` if required). Use the installed MuJoCo version and document it. Headless mode optional for tests; provide a GUI for inspection.
- Do not claim to have run or validated the model unless actually executed; report limitations, collisions, and any parameter changes explicitly.
