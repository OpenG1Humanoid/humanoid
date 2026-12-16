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

### Shoulder pitch servo lead

![shoulder pitch cable route](../../Assets/shoulder_pitch_cable.png)

The shoulder pitch servo (DS3235) lies on its side in the shoulder block with its far end towards the
back. Its lead comes out of that end, low down. It now runs **into the torso**:

1. A **groove** 2.8 mm deep runs behind the far end of the servo, from where the lead comes out back
   towards the hatch side and down past the bottom of the case.
2. A **drop shaft** (11 × 13 mm) goes from under the far end of the servo straight down through the
   cradle floor into the torso, between the 2020 top rail and the back crossbar. The plug goes through it.

Fitting: push the plug down the shaft first, lay the lead in the groove, then slide the servo into its
pocket and close the hatch. The old slot that led the cable out to the shoulder face, under the turning
arm, has been filled, so the hatch is now solid there.

Checked on both sides: the lead has at least 1.35 mm all round along the whole route with the servo in
place, a 7.6 × 3.5 mm servo plug passes down the shaft with 2.7 mm to spare, and the shaft is 5.5 mm
clear of the aluminium.

Screw holes, countersinks, insert bosses, the neck hole, shoulder servo pockets, bar pads and tray
holes are all in the same places as before. **Hardware list is unchanged.**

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
