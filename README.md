# Hexapod Kinematics Simulator

An interactive 3-D MATLAB simulator for an 18-DOF hexapod (six 3-DOF legs). It implements
single-leg forward and inverse kinematics, tri-pod and wave gaits, turning in place, body
translation and body rotation, and drives them from a transmitter-style on-screen controller
modelled on a Futaba T10J radio. It is a kinematic visualisation and algorithm-testing tool,
not a dynamics simulator.

> Status: simulation only. Not yet validated on hardware...yet.

---

## 1. What it does

- Computes joint angles for all 18 joints from foot targets using closed-form inverse kinematics.
- Draws the robot from the forward-kinematics (DH) chain, so the picture is an independent check of the IK.
- Generates two walking gaits: **tri-pod** and **wave**.
- Walks in any direction, strafes, and turns in place.
- Applies **body translation** (X, Y, Z) and **body rotation** (roll, pitch, yaw) with the feet planted.
- Flags any foot target outside the leg's reach.
- Provides a radio-style control interface (two sticks, a 2-position switch, a 3-position switch and a knob), plus keyboard control.

## 2. Quick start

Requirements: MATLAB (developed and run on R2024a). No toolboxes needed.

```matlab
>> hexapod_sim
```

Close the figure window to stop the simulation. If MATLAB prints "Operation terminated by user" you
stopped it with Ctrl+C; closing the window is the clean way to exit.

### Controls

| Control | Function |
|---|---|
| **Ch7** (3 buttons) | Tri-pod gait (up) / Body control (mid) / Wave gait (down) |
| **Ch6** (toggle) | Chooses what the Ch10 knob does: **Yaw** or **Z** |
| **Ch10** (knob slider) | `-Yaw / +Yaw` or `-Z / +Z`. Stays where you leave it. |
| **Right stick** | Body control: body X / Y. Walking modes: walk X (strafe) / Y (forward). |
| **Left stick** | Body control only: roll (x) / pitch (y). Inactive in walking modes. |

The knob's meaning depends on the mode:

| Mode | Knob set to Yaw | Knob set to Z |
|---|---|---|
| Body control | Body yaw angle (up to ±20°) | Body height offset (up to ±40 mm) |
| Tri-pod / Wave | Turn-in-place rate | Body height offset |

Keyboard (click the 3-D plot once if keys do nothing):

| Keys | Action |
|---|---|
| W A S D / arrow keys | Right stick |
| I J K L | Left stick |
| Q / E | Knob − / + |
| 1 / 2 / 3 | Ch7: tri-pod / body / wave |
| F | Toggle Ch6 (Yaw / Z) |
| Space | Centre sticks and knob |

Sticks spring back to centre when released. Switching modes zeroes the yaw knob so the robot
never starts turning by surprise.

## 3. Robot model

### Geometry

| Parameter | Value | Meaning |
|---|---|---|
| `L1` | 42.25 mm | Coxa (hip yaw joint to hip pitch joint) |
| `L2` | 120 mm | Femur |
| `L3` | 180 mm | Tibia |
| `C1` | 107.25 mm | Body centre to the mount of legs i and l |
| `C2` | 145.635 mm | Body centre to the mount of legs j, k, m, n |
| `beta` | 57.53° | Direction of the leg j axis from the body X axis |
| `Xhome` | 170 mm | Home foot position along the leg axis |
| `Zhome` | −100 mm | Home foot height below the leg origin (body height H = 100 mm) |
| plate thickness | 24 mm | **Assumed.** Used for drawing only. |

Leg order and axis directions in the body frame (X right, Y forward, Z up):

| Leg | i (1) | j (2) | k (3) | l (4) | m (5) | n (6) |
|---|---|---|---|---|---|---|
| Axis angle | 0 | β | π−β | π | π+β | 2π−β |
| Mount distance | C1 | C2 | C2 | C1 | C2 | C2 |

### Joint conventions

`θ1` swings the leg about the vertical axis, `θ2` lifts the femur and `θ3` is the knee.
At home the angles are `θ = [0°, 39.6°, −118.29°]`, which matches the source slides.

## 4. Mathematics

### Single-leg inverse kinematics

```
θ1 = atan2(Yp, Xp)
r2 = hypot(Xp, Yp) − L1
r1 = sqrt(Zp² + r2²)
φ2 = atan2(Zp, r2)
φ1 = acos((L3² − L2² − r1²) / (−2·L2·r1))
θ2 = φ1 + φ2
φ3 = acos((r1² − L2² − L3²) / (−2·L2·L3))
θ3 = −(π − φ3)
```

If `r1` is outside `[|L3−L2|, L2+L3]` the target is unreachable. It is clamped and the title bar
shows a warning.

### Single-leg forward kinematics

Standard DH with link parameters `(a, d, α, θ) = (L1, 0, 90°, θ1), (L2, 0, 0, θ2), (L3, 0, 0, θ3)`.
The robot is drawn from these transforms, and the foot position is
`x = (L1 + L2cosθ2 + L3cos(θ2+θ3))cosθ1` (similarly for y and z).

### Gait generation

The swing foot follows a quadratic Bézier curve and the stance foot a straight line back:

```
P1 = [−T/2, S]    P2 = [0, S + 2A]    P3 = [T/2, S]
curve(t) = (1−t)²·P1 + 2(1−t)t·P2 + t²·P3,   t ∈ [0, 1]
```

`T` is the stride length, `A` the step height and `S` the home height. Peak foot lift equals `A`.

| Gait | Swing fraction | Leg timing |
|---|---|---|
| Tri-pod | 1/2 | i, k, m together; j, l, n half a cycle later |
| Wave | 1/6 | One leg at a time in the order i, j, k, l, m, n |

Each foot's stride is a vector in the body frame, so strafing and turning use the same code as walking:

```
D = (T/2) · ( [vx vy] + w · [−hy hx] / Rn )
```

where `h` is the foot's home position relative to the body centre and `Rn` is the largest home
radius. Body speed and yaw rate follow from the stance fraction `f`:
`v = T·cmd / (f·Tc)` and `ω = T·w / (Rn·f·Tc)`.

### Body translation and rotation

For each foot, the target in the unrotated frame `F` becomes a leg-frame point through

```
Pn      = Rrev · (F − C)                      body translation + reverse Euler rotation
footLeg = Rz(−axis) · Pn + [−Ck, 0, 0]        body frame to leg frame
Rrev    = R(−α) R(−ψ) R(−γ) = (Rbody)ᵀ        Rbody = Ry(roll) · Rx(pitch) · Rz(yaw)
```

Because feet are fixed in the ground frame, the body appears to move or tilt around them. Limits:
translation ±50 mm in X and Y, ±40 mm in Z; tilt ±12°; body yaw ±20°.

### Sign conventions

Rotations are right-handed about the body axes: **+roll** lowers the right side (about Y),
**+pitch** raises the nose (about X) and **+yaw** turns counter-clockwise (about Z).

## 5. Implementation notes

1. Swing trajectory. The swing foot follows a quadratic Bézier curve, B(t) = (1−t)²·P1 + 2(1−t)t·P2 + t²·P3 for t ∈ [0, 1], with control points P1 = [−T/2, S], P2 = [0, S + 2A] and P3 = [T/2, S]. The peak foot height above the stance line is exactly A. The stance foot returns along a straight line from +T/2 to −T/2.
2. Leg placement. Each foot's home position in the body frame is (Xhome + Ck) along its leg axis direction, where Ck is C1 for legs i and l and C2 for legs j, k, m and n. This puts every home foot at Xhome = 170 mm from its own hip.
3. Rotation axes. Roll is a rotation about the body Y axis, pitch about the X axis and yaw about the Z axis, all right-handed. The body rotation is Rbody = Ry(roll)·Rx(pitch)·Rz(yaw), and the feet receive its transpose, Rrev = Rbodyᵀ.
4. Body translation with rotation. Each foot target F is transformed as Pn = Rrev·(F − C), where C is the body translation. The translation is applied before the rotation, so the feet stay planted when the body moves and tilts at the same time.
5. Radial distance in the IK. r2 is computed as hypot(Xp, Yp) − L1. This is equal to Xp/cosθ1 − L1 and stays well-defined for any θ1.


## 6. Code map

| Function | Role |
|---|---|
| `hexapod_sim` | Window, controller, main loop, drawing |
| `computeLegs` | Gait phase, foot targets, body pose transform, IK and FK for all legs |
| `legIK` | Inverse kinematics for one leg |
| `legFK` | Forward kinematics for one leg (DH chain) |
| `dh` | One DH transform |
| `rx3`, `ry3`, `rz3` | Rotation matrices |
| `gridLines` | Floor grid that follows the body |

The maths functions are pure: no graphics, no global state. They can be tested and reused
separately, and are written so they can later be code-generated.

## 7. Limitations

- Kinematic only: no dynamics, contact forces, friction or slip.
- No servo model: no speed or torque limits, no joint angle limits, no backlash.
- Body plate shape follows the leg mount points; its thickness is assumed.
- Not validated on hardware.

## 8. Roadmap

1. Split the maths into separate files and add a unit-test suite.
2. Add joint-limit checking and a per-joint speed report.
3. Add data logging and export (CSV and MAT) for every signal.
4. Servo-mapping layer: angle to servo command, offsets, directions, calibration.
5. Code generation of the kinematics core to C for an ESP32 or other controller.
6. Hardware validation and comparison against logged robot data.
7. Extension to a 12-DOF quadruped.

## 9. Repository layout

```
hexapod-kinematics-sim/
├── README.md
├── src/
│   ├── hexapod_sim.m            # GUI and main loop
│   ├── hexapod_params.m         # all constants in one place
│   ├── hexapod_legs.m           # gait + body pose + IK/FK for all legs
│   ├── hexapod_ik.m
│   ├── hexapod_fk.m
├── docs/
│   ├── theory.md                # derivations, each linked to the function that implements it
│   ├── conventions.md           # frames, leg order, signs, units
│   ├── user_guide.md            # controls and workflows
│   ├── design_decisions.md      # the deviations in section 5, with reasoning
│   ├── validation.md
│   └── images/
└── assets/                      # screenshots, demo GIF
```

