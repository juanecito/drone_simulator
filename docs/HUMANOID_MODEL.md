# Humanoid Model

How Drone Simulator simulates the humanoid robot: a walking ground drone 1.80 m tall, 50 kg,
with a 2.3 kWh battery. The page covers the body and the ground reaction, the balance
controller (capture point and centre of pressure), where the feet go, the gait, falls,
slipping, water, power, the drawn model and how it was checked. The physics is in
`src/core/physics` (`humanoid_profile`, `humanoid_vehicle`), the model in
`src/core/graphics/humanoid_model`. Frames and conventions are those of the other vehicles
([Flight model](FLIGHT_MODEL.md), §1): world `x` = East, `y` = Up, `z` = South; body FRD.

A humanoid is a **ground drone**: its profile is stored with vehicle type `ground` (so no
database migration), it uses the ground controls and input profiles, and it can be the vehicle
of ground missions. A profile is a humanoid when its JSON has `"locomotion": "biped"`
(`assets/vehicles/ground/humanoid-180cm-50kg.json`).

Everything is implemented from textbook legged-locomotion material: the linear inverted
pendulum, the capture point (divergent component of motion) and footstep placement. No code
from other simulators or games is used, and the model is not based on any commercial robot.

## 1. Body

The robot is **one rigid body** (6 DoF, RK4, as the other vehicles) carried by its feet. The
legs are light next to the torso, battery and head, and they are treated as massless: they
only decide where the ground pushes. Mass properties come from the profile (`body`):
50 kg, centre of mass 0.95 m above the soles, inertias 8.0 / 8.5 / 1.4 kg·m² (roll, pitch,
yaw). Drag uses one `C_d·A` per body axis, as for the rover.

Each tick is split into sub-steps of at most 1 ms (`substepsFor`): the leg servo is stiff
(18 kN/m on 50 kg is 19 rad/s; the body contact points are stiffer still).

The feet are kinematic: a stance foot stays where it landed (unless its sole slides, §6), the
swing foot follows a planned path (§4). Collision points on the head, shoulders, chest, back,
hips, hands and knees stop the body on the ground when it falls; points on the shins and feet
only meet obstacles (on the terrain the legs carry it).

## 2. Ground reaction

While at least one stance leg reaches its foot (hip-to-sole distance ≤ leg + ½ foot), the
legs apply **one force** at the centre of pressure `q` on the ground, inside the support
polygon (the convex hull of the soles in contact, shrunk by 1 cm):

- **Vertical:** a height servo holds the centre of mass at its standing height `h₀`:
  `F_y = m·g + k·(h₀ − h) − c·v_y`, clamped to `[0, F_max]` (k 18 000 N/m, c 1 700 N·s/m,
  F_max 1 600 N).
- **Horizontal:** the force of the **linear inverted pendulum**, on the line from the centre
  of pressure through the centre of mass: `F_h = F_y·(c − q)/h`. With `F_y ≈ m·g` this gives
  `c̈ = ω²·(c − q)`, `ω = √(g/h)` (3.2 s⁻¹, a pendulum period of 1.96 s).
- **Posture:** a PD servo holds the body upright (1 Hz, damping 0.9) and at the reference
  heading. Its tilt torque is produced by shifting the centre of pressure by
  `Δ = (τ_z / F_y, −τ_x / F_y)` (the ankle and hip strategy); what the soles cannot give is
  left over and the body tilts. The yaw moment is a free moment of the soles, limited to
  `μ·N·arm` (arm 0.3 × foot length on one foot, half the distance between the feet on two).
- **Friction:** the force is kept inside the friction cone of the soles (§6).

## 3. Balance: the capture point

The capture point (divergent component of motion) is `ξ = c + ċ/ω` (horizontal). It is the
point where the robot would have to put its centre of pressure to come to rest, and it runs
away from the centre of pressure: `ξ̇ = ω·(ξ − q)`. Balance is steering `ξ` with `q`:

- **Standing:** `q = ξ + k_ξ·(ξ − ξ_ref)` with `ξ_ref` midway between the feet
  (`dcmGain` 1.5). Clamped to the polygon, it holds the robot over its feet.
- **Walking:** each step plans where the capture point must be when it ends (`ξ_end`, §4).
  With `T_r` left in the step, the constant centre of pressure that takes it there is
  `q = (ξ_end − ξ·e^{ωT_r}) / (1 − e^{ωT_r})` (deadbeat).

When `q` would have to leave the polygon, it stops at the edge and the capture point keeps
running away: then only a step can save the robot.

## 4. Footsteps

**Steady walking.** At speed `v` and step time `T` (0.5 s), the step length is
`L = v·T` (at most 0.70 m forwards, 0.35 m backwards), the feet `w` apart sideways (0.22 m).
The next foothold is `L` ahead of the stance foot and `w` to the side. For the gait to repeat
itself, the capture point at the end of each step must sit at a fixed offset from the next
foot:

- sagittal: `d_x = L / (e^{ωT} − 1)` (ahead of it),
- lateral: `d_y = w / (e^{ωT} + 1)` (towards the old stance foot).

**Push recovery.** The swing foot heads for where it can catch the capture point predicted at
touch-down: `p = ξ_end − d`, with `ξ_end = q + (ξ − q)·e^{ωT_r}`. Steps are limited to the
legs' range: no cross-over steps, at least 3 cm wider than a foot, at most 2.5 step widths
out, within reach of the hips. When the capture point is already beyond that range, the foot
lands early (after half a step) as far out as it goes, and the next step catches the rest.
Standing, a capture point more than 5 mm outside the soles starts a step with the foot on that
side.

**Terrain.** A foothold must take the whole sole: heel and toe within 4 cm of the plane under
the centre of the sole, no higher than a step up (0.22 m) above the stance foot. If the planned
spot fails, shorter steps towards the place beside the stance foot are tried. The swing foot
rises by the clearance (8 cm) plus any step up.

**Looking ahead.** While walking, the robot probes the ground ahead over its stopping distance
(`v²/4a + 2·v·T + ½ foot + 0.3 m`) on the centre line and both foot lines. A rise higher than
a step up blocks walking in that direction: it stops in front of it, standing. Turning away by
more than 0.5 rad or walking the other way frees it.

## 5. Gait

| State | What happens |
|---|---|
| **Standing** | Both feet bear weight, `ξ` held midway between them. A walking or turning command starts a weight shift; a push starts a step. |
| **Shifting** | The capture point moves over the first stance foot (≤ 0.8 s). A right turn starts on the left foot. |
| **Walking** | Single support; the swing foot follows a smooth path to its foothold, the heading turns at the commanded rate (at most 0.6 rad ahead of the stance foot). At touch-down the feet swap. |
| **Fallen** | The legs let go; the body falls on its collision points. Reset to get up. |

It stops on both feet when there is no command, the body is slower than 0.25 m/s, the last step
was shorter than 0.15 m and the capture point is inside the feet.

**Commands** (ground controls): drive = walking speed (1.4 m/s forwards, 0.5 m/s backwards,
expo 0.2, ramped at 0.8 m/s²), steering = turn rate (60 °/s). Arming, failsafe (0.5 s RC loss ⇒
stop and stand) and modes come from the rover's drive controller; the robot ignores its motor
outputs.

## 6. Friction and slopes

The ground reaction is limited to the friction cone of the stance soles:
`μ = μ_surface · soleGrip`, with the same surface table as the rover's tyres (`surface.hpp`).
On a foothold steeper than the ankles allow (25°) the sole rests on its edge and holds no more
than `tan 25°`. A sole that slides skates along with the body (`SLIPPING` on the HUD).

Steepest slope it walks up (Vehicle tab, from the same equations):

| Surface | Paved | Grass | Dirt | Sand | Snow | Mud |
|---|---|---|---|---|---|---|
| Slope | 25° | 25° | 25° | 25° | 16.7° | 19.3° |
| Limit | ankles | ankles | ankles | ankles | soles slip | soles slip |

## 7. Falls, water, battery, stuck

- **Fall:** tilted more than 40°, or the centre of mass lower than 0.55 × its standing height,
  for 0.25 s ⇒ `Fallen`, a rollover event ("Fell over — reset the robot"), disarmed; arming is
  refused until a reset (`ArmBlock::RolledOver`).
- **Crash:** a body part hitting the ground faster than 7 m/s.
- **Water:** wading up to 0.5 m deep; deeper water drowns the electronics (as the rover).
  Water drags the part of the body in it.
- **Battery:** empty ⇒ the servos let go and it falls.
- **Stuck:** asked to walk for 5 s without moving 0.3 m ⇒ stuck event.

## 8. Power and battery

Battery power is

`P = P_compute + P_standing + W⁺/η + CoT·m·g·v` (the last term while walking),

with `P_compute` 100 W (computers, sensors, radios), `P_standing` 60 W (servos holding the
robot up), `W⁺` the positive mechanical work of the legs (ground reaction · body velocity,
torque · angular velocity), `η` 0.65 and `CoT` 0.25 the walking losses. Fallen, only the
computers draw power.

The pack is Li-ion 14S, 45 Ah, 10 kg (52 V, 2.36 kWh). Reference figures:

| Figure | Value |
|---|---|
| Top speed | 1.4 m/s (5 km/h), 0.70 m steps, 120 steps/min |
| Standing | 160 W, 12.5 h |
| Walking at 0.98 m/s (70 % of the top) | 328 W, 6.1 A, 6.1 h, 21.6 km |

For the estimate, the pendulum work per step is `½·m·ω²·(L/2)²` (the speed swing over each
stance foot), so `P_pendulum = m·ω²·L² / (8·T·η)`; 85 % of the energy is used.

## 9. In the app

- **Vehicle tab:** with the humanoid selected the editor shows its groups (body, legs, gait,
  balance, power, battery, sensors, limits, head camera) and its figures (top speed, cadence,
  pendulum period, battery energy, standing and walking endurance, range, slopes).
- **Model:** a procedural, generic robot (`HumanoidModel`): torso, pelvis, head with visor and
  camera, battery pack on the back. Legs are solved from the hips to the simulated feet by
  two-bone inverse kinematics (knees forwards); arms swing against the legs; two head lamps
  (`L`). A model file (FR-GFX-12) replaces the torso and head; the limbs stay.
- **Cameras:** the chase camera follows at 2.5 × the height; the FPV camera sits behind the
  visor (eye height about 1.65 m).
- **HUD:** the ground HUD, with the gait instead of the wheel slip (`STEP 0.6 m 118/min`, or the
  state and its power), the mode with the gait (`Manual Walking`), `LOSING BALANCE` from 12°
  of tilt (red from 25°), `SLIPPING`, `FALLEN — PRESS R TO RESET`. No wheel gauge.
- **Simulation tab:** gait, steps, step length, cadence, tilt, balance margin, foot loads,
  power and the commands.

## 10. Checks

`tests/unit/humanoid_test.cpp` (21 tests) checks the profile (loading, round trip, 2.3 kWh,
rejected values, derived figures) and the walker on the full simulation:

- stands still; walks 1.4 m/s straight, 0.5 m/s backwards; turns on the spot at about 60 °/s;
  walks a circle; stops on both feet;
- recovers from shoves of 0.6 m/s backwards, 0.5 m/s sideways, 0.4 m/s forwards; falls from a
  3.5 m/s shove and refuses to arm until reset;
- climbs 15° of grass; slips on 20° of packed snow; cannot climb 30° of asphalt (past the
  ankles' 25°); stands upright on a 12° slope;
- steps up a 0.15 m ledge, stops standing before a 0.6 m wall (stuck event), walks off when
  turned away;
- wades 0.3 m of water, drowns in 0.7 m; collapses with an empty battery; stands on failsafe;
- walking power within ±25 % of the Vehicle tab figure; deterministic, stable at 1/240 s ticks.

`graphics_test.cpp` checks the leg inverse kinematics, the arm swing and the lamps;
`sim_test.cpp` the HUD; `simulation_panels_test.cpp` selecting, walking, drawing, lighting and
editing the humanoid in the app.
