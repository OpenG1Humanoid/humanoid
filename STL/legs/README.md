# Legs for the 6512 actuator (MAD M6C12)

![Legs](../../Assets/legs_6512.png)

Every leg joint and the waist now take a complete Berkeley 6512 actuator: Ø88 x 66 mm, unmodified.
It slides into a round pocket from the output side and screws in from behind, so it can come out again.

**Before printing a leg, print `fit_test_6512_pocket.stl` and `fit_test_6512_output.stl`** and try them on one finished actuator.
The 6512 sizes were measured from the robot meshes Berkeley publishes, not from the actuator's own print files.

## What changed
| Part | Change |
|---|---|
| `pelvis_*_half_waist` | Pockets for both hip pitch actuators and the waist. Each leg sits **6 mm further out**. The waist output is 13.8 mm higher (z 16). New lugs join the halves; no stator carrier |
| `*_hip_pitch_link_integrated` | Bigger hip roll pocket, new bolt pattern |
| `*_hip_roll_link_integrated_yaw` | Hip yaw pocket now holds the whole actuator (the old one was only 32.5 mm deep, with no room for a motor) |
| `*_hip_yaw_link_knee_integrated_yaw` | Bigger knee pocket, 7 mm longer on the inside of the knee. Bolts to the hip yaw output through 6 long holes |
| `*_knee_link_ankle` | Both ankle actuators moved down, to 97.2 and 188.7 mm below the knee (were 60.1 and 135.1) |
| `*_knee_link_integrated` | Shin without ankle motors: new knee bolt pattern |
| `waist_yaw_link_integrated` | Bottom shortened to z 16, new bolt pattern. The top is unchanged |
| `ankle_crank` | New bolt pattern, wider hub |

Unchanged: the feet and `*_ankle_roll_link_ears`.

**Delete:** `waist_stator_carrier.stl`, `pelvis_*_half_integrated.stl`, `hipyaw_generator.py`, `HIP_YAW.md` and the 5010 files in `actuator/`.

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
3. **Waist:** fit only the motor shell, with its motor and encoder, and screw it down from above. Wires out of the back slot. Then add the gearbox on top with its own long screws, and the waist yaw link.
4. **Hip pitch link** onto the hip pitch output, through the holes in its outer side. Do this before the hip roll actuator goes in.
5. **Hip roll actuator** into the hip pitch link, screwed from behind.
6. **Thigh** onto the hip yaw actuator on the bench: M3x16 up the 6 long holes (up to about 185 mm deep, Ø7.6, for a 2.5 mm hex bit on a long 1/4" extension).
7. Slide that into the **hip roll link** and fit its 6 screws from above.
8. **Hip roll link** onto the hip roll output, from the front.
9. **Knee actuator** into the thigh, then the shin onto it. **Ankle actuators** into the shin, then the cranks.

Motor and encoder wires leave through the open back of each pocket.

## Checks
Every link and actuator against the others, one joint at a time: hip pitch -145 to 165°, hip roll -30 to 170°, hip yaw ±155°: clear.
**Knee: -5 to 160°** (stock G1 goes to 165°). Combined poses, strength and printing have not been tested.

Ankle rods, centre to centre: about 195 mm (upper) and 104 mm (lower), by calculation.

**Simulator:** move the hip pitch joints from y = ±0.064452 to ±0.070452 m.

## Rebuild
`python3 tools/leg_6512/recut.py <old 5010 STL/legs folder> <output folder>` (needs numpy, trimesh, manifold3d). All sizes are at the top.
