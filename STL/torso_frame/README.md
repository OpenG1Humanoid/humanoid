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
servo lies on its side, spline end to the front, far end to the back of the torso.

- **Ear slot.** A 20.4 mm wide slot runs from the hatch face down to a seat 0.1 mm under the ears, so the
  servo slides straight in from the hatch side with its ears on and stops on them. Before, the ear slot was
  only at the bottom, so the ears hit the pocket for the last 10 mm.
- **Ear screws.** 4 × **M3 heat-set inserts** (hole Ø4.0 × 6 mm) in the seat under the ear holes. Fit
  **M3×8** socket heads down through the ears with the hatch off. There is a straight run down to each one.
- **Lead.** It leaves the end face of the servo away from the spline (the back end), and that whole face
  is open now, top to bottom. If it comes out up by the spline face (above the ears), it lies in the ear slot,
  then runs down a 6 mm side channel next to the servo, past the far ear and its insert. If it comes out
  lower down, it goes straight into the 5.5 mm cable bay behind the face. Both lead to an 11 × 13.5 mm
  **drop shaft** through the floor of the block into the torso, between the 2020 top rail and the back
  crossbar. The plug fits down the shaft.

![far end openings](../../Assets/shoulder_pitch_far_end.png)

Fitting: push the plug down the side channel or bay and out through the shaft, slide the servo in with the lead lying in it, screw
the ears down, then fit the hatch. The block's bolt counterbores are now Ø9.6 (was 10.5) so there is more
wall round the back inserts. The M5 socket heads still fit.

Checked on both sides with a servo model that includes the ears and spline boss: it slides in from 40 mm
out without touching anything and seats clear of the hatch. The lead has at least 0.9 mm all round from
anywhere on the far end face (above or below the ears) down into the torso, the plug clears the shaft by 1.5 mm, and the
route is 1.6 mm clear of the aluminium. The insert walls are 1.6–2.6 mm, with a 1.8–3 mm floor.

Screw holes, countersinks, insert bosses, the neck hole, shoulder servo pockets, bar pads and tray
holes are all in the same places as before. **Extra hardware:** 8 × M3 heat-set inserts and 8 × M3×8 socket heads (4 of each per shoulder) for the shoulder pitch servo ears.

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
