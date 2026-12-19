# Torso frame parts (smooth rebuild)

Printed skin and trays that bolt onto the 2020 aluminium torso frame. `robot_assembly.scad`
imports the files in this folder directly (they are in the torso frame), so the assembly is unchanged.

![before / after](../../Assets/torso_smooth_before_after.png)

## What changed

The old parts came from a voxel generator, so the insides were stepped in 0.5 mm terraces, the seam
edges were ragged and the outer skin was faceted. They are now rebuilt from a smooth distance field:

- **Outer skin** follows the original G1 torso shell, lightly smoothed (1.5 mm blur). Half the skin is
  within 0.03–0.06 mm of the original; at creases and tight edges it can sit up to ~0.6 mm inside.
- **Insides** are a true 3 mm skin (4 mm on the shoulder blocks) parallel to the outside, with no steps.
- **Seams** between front / back / top / blocks are clean flat cuts.
- **Hatches** now have a 0.15 mm fit gap all round (they were face-to-face with the shoulder blocks).
- A stray 1.7 mm lip under the hatch opening on the shoulder blocks is gone.
- The bottom lip of the front/back panels starts ~3 mm above the waist plate instead of ~0.5 mm.

### Shoulder pitch servo: ears, screws and lead

![shoulder pitch servo pocket](../../Assets/shoulder_pitch_ears.png)
![shoulder pitch cable route](../../Assets/shoulder_pitch_cable.png)

The pocket now fits a real DS3235 / DS3218 with its mounting ears on (drawing: 40 × 20 × 38.5 mm case,
ears 54.5 mm tip to tip, holes 49.5 × 10 mm, underside of the ears 27.7 mm above the case bottom). The
servo lies on its side, spline end (and the lead) towards the front of the torso.

- **Ear slot.** A 20.4 mm wide slot runs from the hatch face down to a seat 0.1 mm under the ears, so the
  servo slides straight in from the hatch side with its ears on and stops on them. Before, the ear slot was
  only at the bottom, so the ears hit the pocket for the last 10 mm.
- **Ear screws.** 4 × **M3 heat-set inserts** (hole Ø4.0 × 6 mm) in the seat under the ear holes. Fit
  **M3×8** socket heads down through the ears with the hatch off. There is a straight run down to each one.
- **Lead.** Like every hobby servo, the lead comes out of the end face under the output shaft (the spline
  end, towards the front of the robot), low down below the ears. Behind the lower part of that face there is
  a 12 mm cable bay, the full width of the servo. It runs down to the floor of the block, where a 14.5 × 17.5 mm **drop shaft** goes
  through into the torso, outboard of the 2020 top rail and behind the front crossbar. The plug fits down
  the shaft. The far end of the servo is closed.

Fitting: push the plug down the cable bay and out through the shaft, slide the servo in with the lead lying in the bay, screw
the ears down, then fit the hatch. The block's bolt counterbores are now Ø9.6 (was 10.5) so there is more
wall round the back inserts. The M5 socket heads still fit.

Checked on both sides with a servo model that includes the ears and spline boss: it slides in from 40 mm
out without touching anything and seats clear of the hatch. The lead has at least 0.9 mm all round from
anywhere on the lower part of the spline-end face down into the torso, the plug clears the shaft by 1 mm, and the
route is 2 mm clear of the aluminium. The insert walls are 1.6–2.6 mm, with a 1.8–3 mm floor.

Screw holes, countersinks, insert bosses, the neck hole, shoulder servo pockets, bar pads and tray
holes are all in the same places as before. **Extra hardware:** 8 × M3 heat-set inserts and 8 × M3×8 socket heads (4 of each per shoulder) for the shoulder pitch servo ears.

### Shoulder blocks: screwdriver access to the frame bolts

![shoulder block bolt access](../../Assets/shoulder_block_bolt_access.png)

Each shoulder block is held to the 2020 top rails by 4 vertical **M5** bolts through its 8 mm base flange.
Their heads sat inside the block, under the domed skin, so you couldn't get a key on them. The blocks now
have the same thing as the top panel: over every flange bolt there is a **Ø9.6 shaft** straight up through
the dome, lined with a 2 mm tube from the bolt seat to the skin. An M5 socket head drops down the tube onto
its hole (it can't fall into the block), and a long 4 mm hex key reaches it from the top (about 57 mm down).

- The tubes stop just under the outer skin, so the outside shape is unchanged apart from the 4 holes.
- Every shaft is clear from the top all the way down to the bolt seat.
- The shaft at the back, next to the hatch (x −39, |y| 75), passes the servo pocket wall and the hatch screw
  boss; both are joined to its tube wall, and the hatch screw's pilot hole is untouched.
- Nothing else on the blocks changed. No clash with any other torso part; still one watertight shell.
- In the print orientation (lying on the inner face) the shafts print as horizontal Ø9.6 holes; they
  bridge fine, or let the supports you already use for the servo pocket roof reach in.

Fitting: put the shoulder block on the rails, drop the 4 M5 bolts down the shafts and tighten them with a
long hex key. Then fit the servo and hatch as before.

## Checks (all parts)

| check | result |
|---|---|
| watertight, single shell, no non-manifold edges (as a slicer loads them) | all 10 parts + print copies |
| fits a 220 × 220 × 250 mm bed | all |
| overlaps between any two parts or with the aluminium | none |
| front / back / top / blocks slide off along their removal axis | clear (0 mm³ collision) |
| thinnest walls (1st percentile) | panels 2.2–3.0 mm, top 1.7 mm (head socket floor, same as before), blocks 2.4 mm, hatches ~1.0 mm (same as before), plate/trays 3.5–4 mm |

Full numbers are in `checks.json`.

## Printing

`print/` has every part already turned and sitting on the bed at z = 0. Suggested set-up
(`print/orientation.json` has the details):

| part | qty | lies on | supports |
|---|---|---|---|
| front_panel | 1 | top seam (upside down) | yes, ~36 cm² (screw bosses + lower lip) |
| back_panel | 1 | top seam (upside down) | yes, ~24 cm² |
| top_panel | 1 | front seam | yes, ~49 cm² (head socket) |
| shoulder_block_L / _R | 1 each | inner (centre-line) face | yes, ~52 cm² (servo pocket roof) |
| hatch_L / _R | 1 each | inside face | none |
| bottom_plate | 1 | top face (upside down) | none needed (0.8 cm² of countersink) |
| compute_tray, driver_tray | 1 each | flat | none |

PLA or PETG, 0.2 mm layers, 3–4 walls, 15–20 % gyroid is plenty; the skin is only 3 mm, so 4 walls at
0.45 mm makes the panels effectively solid. Tree/organic supports are easiest to clean off the curved
panels. The front and back panels are ~214 × 217 mm, so they need most of a 220 × 220 bed.

## Re-generating

The generator lives in `tools/torso_smooth/` (see its README).

The shoulder-block bolt shafts were added afterwards by `tools/torso_fixes/shoulder_bolt_access.py`, on top of the generated blocks:

```
cd tools/torso_fixes
python shoulder_bolt_access.py ../../STL/torso_frame out_bolt_access   # writes both blocks and their print/ copies
```

Run it once only. `BORE_D` and `WALL` are at the top. Copy the results over `STL/torso_frame/`.
