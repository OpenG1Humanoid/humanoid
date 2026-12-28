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

### Shoulder hatches: recess for the servo

![shoulder hatch servo recess](../../Assets/shoulder_hatch_servo_recess.png)

The hatch's underside sat only 0.6 mm above the top of the shoulder pitch servo's case as drawn (38.5 mm tall). The real servos stand 1–2 mm taller than that, so they pushed the hatch out until it stood proud of the shoulder block and the arm's pitch link couldn't go on.

- **Recess:** each hatch now has a recess on its underside the shape of the servo's case (40 × 20 mm + 0.5 mm all round), **3 mm deep**. A case up to about 3 mm taller than the drawing still leaves the hatch sitting flush.
- **Horn opening:** over most of the servo the hatch is 8–9 mm thick, so at least 5.5 mm is left. Round the horn opening the hatch was only 2.4 mm thick, inside the recess the arm's hub sits in, so there the recess goes through and the opening gets bigger over the servo. It's covered by the arm.
- **Unchanged:** the outside, edges, fit gap and screw holes. Still one watertight part, and nothing touches the shoulder block.
- **Printing:** the hatch prints on this face, so the recess just opens onto the bed. No supports.

Reprint `hatch_L` and `hatch_R` (or the `print/` copies). Nothing else changes.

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

The hatch servo recess was added by `tools/torso_fixes/hatch_servo_recess.py`:

```
cd tools/torso_fixes
python hatch_servo_recess.py ../../STL/torso_frame out_hatch_recess   # writes both hatches and their print/ copies
```

Run it once only. `DEPTH` and `CLEAR` are at the top. Copy the results over `STL/torso_frame/`.

## ESC bay in the stomach, with a Jetson Nano above it

![ESC bay from the front and back](../../Assets/torso_esc_bay_inside.png)
![Vents and fan guard](../../Assets/torso_esc_bay_outside.png)

`esc_tray.stl` holds the B-G431B-ESC1 boards with their daughterboards still attached: **14 places**, for 13 motors
(6 per leg and the waist) and one spare. The boards stand on edge so the air runs between them, from the front vents
to an 80 mm fan in the back panel. The vents are at the front because the boards are right behind them; at the sides
the 2020 posts and the arms are in the way. A **Jetson Nano developer kit** (100 × 80 mm) sits above the fan, ports up.

| Part | Change |
|---|---|
| `esc_tray` | New. Slides in from the front between the front posts and screws to their front faces |
| `back_panel` | Seat for an 80 × 80 × 25 mm fan on the inside, hex guard (31 cm² open), 4 screw holes 71.5 mm apart |
| `front_panel` | Hex vents (33 cm² open) in front of the boards |
| `bottom_plate` | The two Ø14 side cable holes are now 14 × 40 mm slots for the motor cables |
| `compute_tray` | Round window over the fan, and 4 screw posts for the Jetson Nano (holes 86 × 58 mm) |
| `driver_tray` | Shortened to 72.5 mm so the USB plugs fit under it. Its lower bolts moved up to z 133 |

**Print:** files in `print/`, `esc_tray` floor down with no supports, in PETG or ASA (the boards may get too hot for PLA).
Reprint the five changed parts too.

### Hardware
- 80 × 80 × 25 mm fan (or 15 mm thick, which leaves more room) and 4 fan screws from outside, or 4 × M4×35 countersunk with nuts
- 4 × M5×10 **button heads** and T-nuts for the ESC tray (socket heads would touch the front panel)
- 4 × M2.5×10 for the Jetson; they cut their own thread in the posts (Ø2.1 holes)
- 16 × 2.5 mm zip ties, and 3 mm soft foam tape
- Right-angle micro-USB cables for the 4 rear places that sit under the Jetson; straight plugs clear it by only about 3 mm

### Fitting the ESCs
1. Put two strips of foam tape on the fin behind each board, above and below the window.
2. Board against the foam: motor-wire end **down**, USB **up**, MOSFETs facing **away** from the fin. The daughterboard
   end rests on the small ledge.
3. Two zip ties hold each pair of boards that sit back to back on a fin. They run in the notches and the middle
   holes. Snug only: they cross the MOSFETs.
4. Motor wires go straight down through the slot under each board. Use connectors below the tray so it can come out.
5. Slide the tray in from the front and fit the 4 M5 screws. The front panel goes on last.
6. Fan arrow pointing **out of the back**, so the boards get fresh air first.

### Fitting the Jetson Nano
![Jetson tray](../../Assets/torso_jetson_tray.png)

1. Screw the Jetson to the tray on the bench, ports up, DC jack at the robot's left.
2. Slide the tray in from the side, with the panels off, and fit 3 of its M5 bolts. The fourth hole (top, robot's right)
   is hidden behind the Jetson, so leave it empty.
3. Cables go up through the opening in the top of the frame. The DC jack, HDMI/DisplayPort, USB and Ethernet are clear.
   The **micro-USB port is under the frame rail and can't be used**.

### Checked
With mock boards (ESC 41 × 30 mm from ST UM2516, 5 mm pot, 20 mm USB plugs; Jetson Nano 100 × 80 × 29 mm), motor wires,
fan and 2020 frame: nothing overlaps, and the loaded ESC tray slides out forwards without touching the frame. Smallest
gaps: 0.9 mm fan to compute tray, 1.0 mm Jetson ports to the frame, 1.4 mm ESC tray to front panel, 3.0 mm straight ESC
USB plugs to the Jetson heatsink. ESC part heights are estimates and the Jetson hole and port positions come from
other people's measurements, so check both against your boards first. Nothing has been printed, and cooling has not been tested.

![Section](../../Assets/torso_esc_bay_section.png)
![ESC tray](../../Assets/torso_esc_tray.png)

## Battery backpack

Optional clip-on battery pack: see [`../backpack/README.md`](../backpack/README.md). `back_panel` has a new 16 mm hole for the power cable
(centre line, z 138) and two zip-tie slots above it. If yours is already printed, drill it instead.
