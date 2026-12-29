# Legs for the 6512 actuator (MAD M6C12)

![Legs](../../Assets/legs_6512.png)

Every leg joint and the waist now take a complete Berkeley 6512 actuator: Ø88 x 66 mm, unmodified.
It slides into a round pocket from the output side and screws in from behind, so it can come out again.

**Before printing a leg, print `fit_test_6512_pocket.stl` and `fit_test_6512_output.stl`** and try them on one finished actuator.
The 6512 sizes were measured from the robot meshes Berkeley publishes, not from the actuator's own print files.

The actuator's print files are not in this repo: get them from [Berkeley's 6512 page](https://makerworld.com/en/models/1220823-6512-cycloidal-gear-actuator)
and follow the [actuator guide](https://open3dhumanoid.github.io/guides/actuator.html). Each one needs 13 x MR106 bearings, not 1.

## What changed
| Part | Change |
|---|---|
| `pelvis_*_half_waist` | Pockets for both hip pitch actuators and the waist. Each leg sits **6 mm further out**. The waist output is 13.8 mm higher (z 16). New lugs join the halves; no stator carrier |
| `*_hip_pitch_link_integrated` | Bigger hip roll pocket, new bolt pattern |
| `*_hip_roll_link_integrated_yaw` | Hip yaw pocket now holds the whole actuator (the old one was only 32.5 mm deep, with no room for a motor) |
| `*_hip_yaw_link_knee_integrated_yaw` | Bigger knee pocket, 7 mm longer on the inside of the knee. Bolts to the hip yaw output through 6 long holes |
| `*_knee_link_ankle` | Both ankle actuators moved down, to 97.2 and 188.7 mm below the knee (were 60.1 and 135.1) |
| `*_knee_link_ankle` (29 Dec) | **Reinforced shin**, see below |
| `*_knee_link_integrated` | Shin without ankle motors: new knee bolt pattern |
| `waist_yaw_link_integrated` | Bottom shortened to z 16, new bolt pattern. The top is unchanged |
| `ankle_crank` | New bolt pattern, wider hub |

The feet and ankles are new too, see **Ankle on 6803 bearings** below.

**Delete:** `waist_stator_carrier.stl`, `pelvis_*_half_integrated.stl`, `hipyaw_generator.py`, `HIP_YAW.md` and the 5010 files in `actuator/`.

## Reinforced shin (`*_knee_link_ankle`)

![Reinforced shin](../../Assets/shin_reinforced.png)

One continuous calf shape in place of two thin round housings:
- **Knee yoke:** a raised, bevelled plate 7 mm thicker round the knee bolts, blended into the shin guard.
- **Front spine:** the empty gap behind the shin guard is filled, apart from a flat 26 x 4.4 mm cable duct. The duct is open at the top, with a slot on each side between the motors.
- **Calf:** up to 10 mm more material behind the motors.
- **Ankle:** a smooth taper instead of a step. The two loose decorative bars at the front are gone; they touched the foot with the toes pulled up.

The motors, screws, cranks and rods fit exactly as before.

![Stress before and after, 120 N sideways push at the ankle](../../Assets/shin_stress.png)

| Load at the ankle | Peak stress before | after | Ankle moves before | after |
|---|---|---|---|---|
| Landing, 600 N | 13 MPa | 9 MPa | 8.3 mm | 3.3 mm |
| 120 N sideways, outwards | 22 MPa | 9 MPa | 14 mm | 6 mm |
| 120 N sideways, inwards | 26 MPa | 14 MPa | 22 mm | 9 mm (5 mm with a solid top) |
| Knee motor at 20 Nm | 14 MPa | 6 MPa | 5.7 mm | 1.7 mm |
| Push-off, both ankle motors at 20 Nm | 30 MPa | 9 MPa | 12 mm | 2.8 mm |

Simulated for a 20 kg robot, printed with 5 walls and about 25 % infill. It treats the plastic as equally strong in every direction,
which prints are not: layers pull apart more easily. Use it to compare the two shapes, not as a promise of strength.

**Print:** PETG, 5 walls or more, 25-30 % infill, and the **top 100 mm (the knee end) solid**. About 100 g more plastic per shin.
The shin is 360 mm long, so it needs a tall printer or a split.

**Knee limit:** set it to 150° (2.618 rad) in the controller and simulator. Past about 150° the calf meets the thigh.

## Ankle on 6803 bearings

![Ankle](../../Assets/ankle_6803.png)

Both ankle joints now run on **6803-2RS** bearings (17 x 26 x 5 mm), the same as the arm, with a steel M6 bolt through each.

| Part | Change |
|---|---|
| `*_knee_link_ankle`, `*_knee_link_integrated` | Rings Ø40 x 11 mm (were Ø24), 7 mm of wall round each bearing (was 4) |
| `*_ankle_cross_6803` | Replaces `feet/*_ankle_pitch_link.STL`. Solid, 15 mm thick, through-holes for the axles in place of a Ø12 stub |
| `*_ankle_roll_link_ears` | A bearing support in front of the ankle as well as behind it. The G1 foot hangs from one 7 mm long stub at the back. Ø22 hole in the heel for the bolt |
| `ankle_axle_*` | Printed half axles: Ø17 through the bearing, Ø12 into the cross |

The new shins, crosses and feet only fit each other: don't mix them with the old ones.

**Per ankle:** 4 x 6803-2RS, M6x30 and M6x60 socket heads (8.8 or stronger), 2 x M6 nylon lock nuts, and one each of the four `ankle_axle_*`. Double for the robot.

**Putting it together**
1. **Foot, front axle first:** push `ankle_axle_roll_nut` (lock nut in its hex) forwards through the front support from the middle, and leave it under the shoe roof.
2. **Foot bearings:** lower two bearings into the opening and press them outwards into the two supports.
3. **Shin bearings:** press one into each ring from the outside, down to the lip.
4. **Roll joint:** drop the cross in between the foot bearings. Pull the front axle back through its bearing into the cross. Push `ankle_axle_roll_head` in through the heel hole and fit the M6x60, also through the heel.
5. **Pitch joint:** lower the shin rings over the cross. Tilt the foot about 10° away from the side you're working on, so the axle clears the shoe rim. Fit `ankle_axle_pitch_head` and `ankle_axle_pitch_nut`, then the M6x30.
6. Tighten until the play goes, about 2 Nm. The bolts clamp printed parts, so don't go by feel for steel. The foot must still swing freely.

**Print:** crosses flat on their side, axles flange down, both solid (100 %). Foot: 5 walls or more, with the two supports solid if your slicer allows it. Print one axle first and check it slides into a bearing.

**Checked:** pitch -50 to 30° with roll ±15°: foot clears the shin by 0.7 mm or more and the cross by 0.4 mm. Every part has a clear path in.
Peak stress in the shin rings: 9 to 6 MPa for a 120 N side push at the sole, 11 to 9 MPa with the toe caught and twisted (before the last 0.4 mm trim for clearance).
The cross, axles and foot supports have not been simulated, and nothing has been printed.

## Screws
| Where | Screws |
|---|---|
| Actuator into its link, from behind | 8 x M3x12 **countersunk** into the nuts in the back of Berkeley's motor shell. Hip yaw: 6 |
| Waist motor shell into the pelvis | 8 x M3x10 socket head, from above, into 8 M3 heat inserts in the pocket floor |
| Link or crank onto an output | 6 x M3x16 socket head into the output shaft's inserts |
| Pelvis halves | 7 x M3x12, 7 M3 heat inserts in the left half, 2 x Ø4 dowels (20 mm) |

Fit M3 nuts in the 8 hex pockets in the back of each motor shell (on the 40 mm radius) before the motor goes in. Leave them out of the waist one:
its screw heads sit there. If a head is tight, open the pocket to 6 mm with a drill.

## Order that works
1. **Hip pitch actuators:** with the pelvis halves apart, slide one into each half from the outside. Screw from the split plane; the heads must sit flush.
2. **Join the pelvis halves** and lead the hip pitch wires out of the slot at the back.
3. **Waist:** fit only the motor shell, with its motor and encoder, and screw it down from above. Wires out of the back slot. Then add the gearbox on top with its own 8 x M3x55 screws, and the waist yaw link.
4. **Hip pitch link** onto the hip pitch output, through the holes in its outer side. Do this before the hip roll actuator goes in.
5. **Hip roll actuator** into the hip pitch link, screwed from behind.
6. **Thigh** onto the hip yaw actuator on the bench: M3x16 up the 6 long holes (up to about 185 mm deep, Ø7.6, for a 2.5 mm hex bit on a long 1/4" extension).
7. Slide that into the **hip roll link** and fit its 6 screws from above.
8. **Hip roll link** onto the hip roll output, from the front.
9. **Knee actuator** into the thigh, then the shin onto it. **Ankle actuators** into the shin, then the cranks.

Motor and encoder wires leave through the open back of each pocket.

## Checks
Every link and actuator against the others, one joint at a time: hip pitch -145 to 165°, hip roll -30 to 170°, hip yaw ±155°: clear.
**Knee: -5 to 150°** with the reinforced shin (stock G1 goes to 165°). Combined poses, strength and printing have not been tested.

Ankle rods, centre to centre: about 195 mm (upper) and 104 mm (lower), by calculation.

**Simulator:** move the hip pitch joints from y = ±0.064452 to ±0.070452 m.

## Rebuild
`python3 tools/leg_6512/recut.py <old 5010 STL/legs folder> <output folder>` (needs numpy, trimesh, manifold3d). All sizes are at the top.

`python3 tools/leg_6512/shin_reinforce.py STL/legs` then makes the reinforced shins (also needs scipy, scikit-image, open3d). Run it last: `recut.py` writes the plain ones.

`python3 tools/leg_6512/ankle.py <folder> <output folder>` makes the crosses, feet and axles. It needs the original feet, so give it the `STL/legs` folder from commit 6b3fbf9 or earlier. All ankle sizes are at the top of that file, and the shin script uses them too.
