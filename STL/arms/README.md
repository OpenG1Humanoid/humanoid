# OpenG1 arm: servo actuators

These are the G1 arm links rebuilt from the stock Unitree meshes to take hobby-servo actuators. The outside shape of each link is the G1 shape. Only these have changed: internal pockets, faces hidden under a mating link, screw holes and cable holes.

Every STL is in millimetres, watertight and a single shell, with consistent normals.

```
left/links/        7 arm links in their G1 link frame (orient them in the slicer yourself)
left/actuators/    one folder per joint; parts are already oriented flat-face-down for printing
right/...          mirror of left, built from the right-hand stock meshes
fit_tests/         print these first (horn pockets, micro-servo ear slots)
```

![Horn pockets and cable channels](../../Assets/arm_horn_and_cable_fix.png)

![Elbow servo lead exit](../../Assets/elbow_cable_exit.png)

![Wrist roll servo lead exit](../../Assets/wrist_roll_cable_exit.png)

## Servos, following the G1 layout

| Joint | Servo goes in | Servo | Notes |
|---|---|---|---|
| Shoulder pitch | Torso shoulder block (your existing pocket) | Standard 40×20 | The arm side is `shoulder_pitch_hornhub` plus a hex socket in the pitch link. |
| Shoulder roll | Pitch link | **Standard 40×20, 35 kg·cm** (DS3235) | Yoke: horn plate in the front ear, **6803** on the back. |
| Shoulder yaw | Top of the upper arm (yaw link) | **Micro 23×12, HV coreless, e.g. SERVOMY SDS1901** | **6805** in the cartridge's top ring around the horn plate. The horn plate keys up into a hex socket in the bottom of the roll link. |
| Elbow | Upper-arm (yaw-link) lobe | Standard 40×20 (DS3218 / DS3235) | Horn screws straight into a horn-shaped pocket in the elbow disc. |
| Wrist roll | Forearm end | Micro 23×12 (MG90S / MG92B) | Front **6805** bearing around the horn plate. |
| Wrist pitch | Wrist-pitch link, lobe 1 | Micro 23×12 | Yoke: horn plate in the front ear, **6803** on the back. |
| Wrist yaw | Wrist-pitch link, lobe 2 | Micro 23×12 | Yoke: horn plate in the front ear, **6803** on the back. |

A standard 40×20 servo only fits coaxially at the shoulder roll and the elbow. Its spline is about 10 mm from one end, so it sweeps a radius of about 32 mm. The shoulder-yaw cylinder (Ø48), the forearm (about Ø56) and the wrist lobes are too small for that.

**The micro servos keep their mounting ears.** Each micro holder (shoulder yaw, wrist roll, wrist pitch, wrist yaw) has a slot at both ends of the servo pocket for the ears. The slot runs from the end the servo goes in to just past the ears, so the servo slides in with its ears on, and its case top still seats on the same face as before, so the spline hasn't moved. Where the ears reach past the holder wall, the link that holds it has a matching relief about 3 mm deep. Both ears are screwed to the holder on every micro joint: there is a block just past each ear with a 1.6 mm pilot over the ear's mounting hole (27.8 mm apart) for an **M2×8 self-tapping** screw. The blocks sit 0.1 mm off the ears, so the case top is still what locates the servo and the screws just pull the ears snug. On the wrists the link relief the ears slide down now runs on past the blocks.

The top of a micro servo isn't just the round gear boss: there is a small knob beside it, towards the middle of the case. The wrist pitch and wrist yaw holders now have a pocket for it (up to Ø6.4, 4 mm tall, centred 7 mm from the spline). The wrist roll and shoulder yaw holders already had room for it.

The slots take a normal 23×12 micro servo ear (MG90S, MG92B, SG90): up to 33 mm tip to tip, with the tab's top face about 4.3 mm below the case top.

**Wrist pitch and wrist roll: ears closer to the case top.** Some micro servos have their ears nearer the top of the case. In these two holders the ears then landed on the screw blocks before the servo was home, so the servo stood proud and the cap wouldn't close. The blocks are now 3.2 mm thinner on the side the ears bear on, so the ears can sit anywhere from 4.3 mm down to 1.0 mm below the case top. The case top still seats on the same face, so the spline, horn plate and cap haven't moved. On the wrist pitch holder the block undersides went from z 19.4 to 22.6 and the pilot in the long block was deepened; on the wrist roll holder the block faces went from z 7.8 to 11.0. The links already had ear relief over that range, so they don't change. Use **M2×5** self-tappers for the ears on these two holders (3 mm of block left to bite into). If your ears end up short of the blocks, tighten the screws only until they're snug, or pack the gap with a washer, so the ears aren't bent.

![Wrist ear blocks trimmed](../../Assets/wrist_ear_blocks_trimmed.png) Check yours on `fit_tests/micro_servo_ear_test.stl` first. The standard servos keep their ears too (the DS32xx ears are aluminium).

Two flange screws sat right where an ear has to pass, so they changed (same holes in the cap and the cartridge flange):
- **Wrist pitch and wrist yaw:** the screw at the corner next to the long end of the servo is now an **M2×12 self-tapping** screw into a 1.6 mm pilot hole in the link (no insert). It goes through the old M3 clearance holes.
- **Wrist roll:** the screw next to the long end of the servo is now an **M3×12 screw tapped straight into the forearm** (2.5 mm pilot hole, no insert).

![Micro servo ear slots](../../Assets/micro_servo_ear_slots.png)

**Shoulder yaw: ears screwed to the holder, lead out of the spline end.** The yaw holder has a block at each end, just above the ears, filling the ear reliefs in the upper arm. Each block has a 1.6 mm pilot over the ear's mounting hole (27.8 mm apart) for an M2×8 self-tapping screw, put in from the open end before the holder goes into the arm. The case top still seats on the same face, and the blocks sit 0.1 mm above the ears, so the screws just pull the ears up snug. The block at the spline end stops 2.4 mm above the horn plate so it clears the horn screws as the joint turns.

The servo lead comes out of the spline end of the case, low down. The holder is open at both ends below the ear blocks, and the upper arm has an opening at the spline end that goes straight out through its side (12 mm wide and 7.2 mm tall, big enough for the plug). It used to be at the other end; that opening is filled back in flush with the outside of the arm. Nothing on the roll link comes within 14 mm of the new opening over the full ±150° of yaw. The floor groove under the servo isn't used any more.

![Shoulder yaw lead opening moved to the spline end](../../Assets/shoulder_yaw_cable_exit.png)

![Shoulder yaw ear screws and cable exit](../../Assets/shoulder_yaw_ear_screws.png)

**Shoulder roll: ear screws and cable.** The standard servo's 4 ear holes (49.5 × 10 mm) each get a screw from underneath, through the ear and up into the step the ears sit against:
- the two at the spline end go into **M3 heat-set inserts** in the holder (M3×8);
- the two at the far end go through 3.4 mm holes in the holder's thin top tab and tap straight into the shoulder pitch link (2.5 mm pilots, M3×10). An insert there would leave only 0.5 mm of wall.

The lead comes out of the far end of the servo, low down. There is now an 11 × 6 mm hole from that end of the servo pocket straight out through the end of the shoulder pitch link, big enough for the plug. The old route (in at the spline end, round the bearing, along the cap) still exists but isn't needed. Checked over the full roll range: the roll link never passes over the new hole.

**Holders that wouldn't go in.** The elbow holder's flange couldn't get past a lip on the face of the upper-arm lobe. The same kind of lip, only smaller, was in front of the shoulder-roll, wrist-roll and wrist-pitch flanges. Each recess is now cut back to the flange and cap outline plus 0.25 mm, from the flange seat out through the face. Every holder now slides in, with its servo in place, without touching the link.

![Shoulder roll screws and cable, elbow lip, wrist knob and ear blocks](../../Assets/arm_servo_mounts.png)

### Torque, rough numbers

The printed arm with hand weighs about 1 kg.
- **Shoulder roll and pitch:** about 18 kg·cm with the arm held out straight. Use 35 kg·cm servos here.
- **Elbow:** about 5–6 kg·cm.
- **Wrists:** about 1.5 kg·cm.
- **Shoulder yaw is the weak joint.** With the upper arm horizontal and the elbow at 90°, it needs about 5 kg·cm. An MG90S (2.2 kg·cm) will sag, so use a metal-geared 23×12 servo rated 5 kg·cm or more.

## Horns

Every joint uses the plastic **4-arm cross horn** that comes in the servo's bag. Its flat face goes into the pocket and its hub boss faces the servo.

| Pocket | Hub | Arm width (root → tip) | Depth | Where |
|---|---|---|---|---|
| Standard | Ø18.0 | 10.6 → 8.4 mm | 3.0 mm (elbow disc: 5.2) | shoulder roll plate, shoulder pitch hub, elbow disc |
| Micro | Ø8.0 | 6.0 → 4.6 mm | 2.2 mm | shoulder yaw, wrist roll, wrist pitch, wrist yaw plates |

- The pocket has a **round hub**, because real horns have a round hub that is wider than the arms.
- On the horn plates and the shoulder pitch hub, the **arm slots run out through the rim**. Horn arms of any length drop in, so cross horns with two long and two short arms fit too.
- The elbow disc's face is visible, so its arms stop at a radius of 21 mm. Snip anything longer.
- On the wrist pitch and wrist yaw plates, the horn sits inside the cartridge's front ring. **Snip arm tips longer than 12.5 mm from the centre.**
- Fix each horn with 4 × M2×6 self-tapping screws through its arm holes into the plate, or glue it in.

### Horn clamps (part B) on the load-bearing joints

Where the arm's weight hangs off the horn, a glued horn isn't enough, so three connections get a screw-on clamp ring: the **shoulder pitch hub** (torso → arm), the **shoulder yaw plate** (the upper arm hangs from it) and the **elbow disc** (forearm). The shoulder roll plate is held by the roll yoke and the wrists sit in brackets, so they stay as they are.

- **Part A** is the existing part, unchanged apart from **4 holes for M2 heat-set inserts** (Ø3.2, 4.6 deep), between the horn arms. The pocket and its hub are exactly as before. The elbow disc also gets a shallow round recess (Ø42.8, 2.16 mm) over its pocket, which only removes the empty top of the pocket above the horn arms and the face between them; the horn arms are still boxed in for their full 3 mm.
- **Part B** (`*_horn_clamp.stl`) is a flat ring that screws down over the horn arms with 4 × **M2×6 countersunk** screws into the inserts, so the horn is trapped between A and B. Glue the horn into part A as before as well. The horn's boss and the servo spline go through the hole in the middle, and the servo's centre screw goes in through the middle as before.

| Joint | Part B | Thickness | Hole in the middle | Room left |
|---|---|---|---|---|
| Shoulder pitch | `shoulder_pitch/*_shoulder_pitch_horn_clamp.stl`, Ø39.8 | 2.0 mm | Ø18.4 | 6 mm to the torso shoulder block |
| Shoulder yaw | `shoulder_yaw/*_shoulder_yaw_horn_clamp.stl`, Ø27.2 | 1.6 mm | Ø12.4 (clears the micro servo's gear boss) | 0.8 mm to the ear block above it |
| Elbow | `elbow/*_elbow_horn_clamp.stl`, Ø42.4 | 2.16 mm | Ø18.4 | sits flush in the disc face, same gap to the holder as before |

The countersunk heads finish flush, so nothing sticks out on the shoulder yaw plate as the ear block passes over it. Print part B flat, countersinks up.

![Horn clamps on the shoulder pitch hub, shoulder yaw plate and elbow disc](../../Assets/arm_horn_clamps.png)
- **Print `fit_tests/horn_pocket_test_std.stl` and `horn_pocket_test_micro.stl` first.** If a horn is tight or very loose, change `HORN` in `tools/arm_fixes/jobs.py` and re-run it (see below).

## Cables

The cable routing below assumes a servo's lead comes out of the **spline end** of the case, low down next to the bottom cover. The elbow, shoulder yaw and wrist roll have their own plug-sized holes at the spline end instead (see the table). Each cartridge has a channel from there to the cable exit slot at the far end. From the exit slot, a 6 mm channel in the link runs toward the torso:
- roll → torso opening
- yaw → straight out of the side of the upper arm at the servo's spline end, through an opening the servo plug fits through, then up the outside to the roll yoke
- elbow → straight out of the upper-arm lobe at the servo's spline end, the end facing away from the shoulder (see below)
- wrist roll → straight out of the side of the forearm's wrist end, from the shaft end of the servo, opposite the old 6 mm channel (see below)
- wrist pitch and yaw → inside the wrist cup and under the neck

| Joint | Cable path inside the cartridge |
|---|---|
| Shoulder roll | The lead leaves the far end of the servo and goes straight out through an 11 × 6 mm hole in the end of the shoulder pitch link. (The older route, round the 6803 bearing and along the cap groove, is still there.) |
| Wrist pitch, wrist yaw | The lead goes into a short tunnel in the spline-end wall, which has a 0.6 mm floor over the bearing bore. It runs round the 6803 in a 4.2 × 3 mm channel, then along a 1.6 mm groove in the cap to the exit slot. |
| Shoulder yaw | The lead leaves the spline end of the servo, low down. The holder is open at that end, and a 12 × 7.2 mm opening in the upper arm at the same end goes straight out through its side, big enough to pass a standard 3-pin servo plug, so the plug doesn't have to be cut off. (The old opening at the other end is filled in.) |
| Elbow | The lead leaves the spline end of the servo, the end facing away from the shoulder, low down next to the bottom cover. An 11 × 6 mm hole (rounded corners) goes from that end of the servo pocket straight out along the servo, through the holder's end wall and the upper-arm lobe (about 21 mm), so the lead and its 3-pin plug push straight out. The forearm stays at least 14 mm clear of where it comes out over the whole elbow range. (The older floor groove towards the shoulder is still there but isn't needed.) |
| Wrist roll | An 11 × 6 mm hole (rounded corners) goes from the shaft end of the servo pocket, low down next to the servo's bottom cover, straight out along the servo through the holder's end wall and the forearm (about 29 mm). It comes out on the side of the forearm's wrist end opposite the old 6 mm channel, so the plug pushes straight out. The wrist roll link never comes near it, and the upper arm stays more than 14 mm clear of it over the whole elbow range, fully folded included. (The older floor groove and 6 mm channel are still there but aren't needed.) |

On the yoke joints, the bottom of the servo sits right over the idler bearing's bore, which turns with the yoke. The channel goes round the bearing so the wire never lies on anything that moves.

Across each joint, the wires run outside with a service loop, as on most hobby-servo arms. Fit plugs after routing.

## Shoulder roll link: solid cup

In the stock G1, the roll link's ears hang off the base through a thin outer skin, with an **empty ring** between that skin and the yaw cylinder, just under the yoke floor. In plastic that is the weak point. The roll link here is your **original** roll link with:

- the empty ring filled **solid**, inside the existing skin, up to the yoke floor. At the front, where the skin is open for the pitch side to swing through, the fill stops 2 mm clear of it over the full roll range. Every new surface is either the original skin, the original yoke floor or that clearance surface, so there are no blobs;
- the side walls between the yoke floor and the ears **thickened inward by up to 4 mm** (about 21 cm³). The new inner face is a constant 4 mm offset of the original wall, or, where the pitch link passes closer, a surface 2 mm clear of it over the full roll range (−95…133°, worked out from the actual pitch link and roll cartridge). The yoke floor stays flat; ~1 mm seams in the skin are closed first;
- the old shoulder-yaw cartridge pocket, its screw holes and the old 6 mm cable hole filled solid (the servo has moved to the upper arm);
- a hex socket in the bottom for the yaw horn plate's key, with a 0.3 mm recess over the plate's shoulder;
- two M3 holes from the yoke floor straight down to the socket for the screws that hold the horn plate. The Ø6.6 head counterbore runs from the yoke floor most of the way down, so the heads sit 10.6 mm above the socket and **M3×16** screws reach 5 mm into the key's inserts (they used to need M3×50). The counterbore is the same diameter as before, so the plastic round it is unchanged; reach the heads with a long 2.5 mm hex key (about 40 mm down from the yoke floor).

![Shorter roll-to-yaw screws](../../Assets/roll_yaw_screws_shorter.png)

The outside G1 shape is unchanged. The roll link gains about 85 cm³ (all inside), roughly 50–80 g of PLA depending on infill. The ears themselves above the roots can't get thicker inward: the pitch link swings within ~2 mm of their inner faces.

![Roll link, original vs new](../../Assets/shoulder_roll_solid.png)

For the strongest part, print the roll link with 5 walls and at least 30 % infill.

- **Best:** lie it on its side, with an ear facing the bed. Each layer then runs continuously from ear to base.
- **Avoid:** standing it on the base. That puts layer lines straight across the ear roots, which is where it breaks.

It needs supports in either orientation.

## Parts per arm

| Item | Qty | Where |
|---|---|---|
| Standard 40×20 servo | 2 (+1 in torso) | Shoulder roll, elbow |
| Micro 23×12 servo | 4 | Shoulder yaw, wrist roll, pitch, yaw |
| 6803-2RS (17×26×5) | 3 | Roll, wrist-pitch and wrist-yaw idlers |
| 6805-2RS (25×37×7) | 2 | Shoulder yaw, wrist roll |
| M3 heat-set inserts (hole Ø4.0) | 41 | incl. 2 in the shoulder-yaw horn plate key and 2 in the upper-arm pocket floor |
| M3×10 socket head | 12 | Cartridge flanges (roll 4, wrist roll 2, wrist pitch 2, wrist yaw 2), shoulder-roll servo ears at the far end (2, tapped into the pitch link) |
| M3×12 socket head | 1 | Wrist-roll flange, the screw next to the long end of the servo: tapped straight into the forearm |
| M2×12 self-tapping | 2 | Wrist pitch and wrist yaw flanges, the screw next to the long end of the servo |
| M2×8 self-tapping | 4 | Micro servo ears → shoulder yaw and wrist yaw holders, 2 per servo (the screws in the servo's bag are fine if they are no longer than 8 mm) |
| M2×5 self-tapping | 4 | Micro servo ears → wrist pitch and wrist roll holders, 2 per servo (the blocks are thinner there) |
| M3×10 countersunk | 4 | Elbow retaining ring |
| M3×8 socket head | 8 | Roll ear → horn plate (4), shoulder-pitch hub (2), shoulder-roll servo ears at the spline end (2) |
| M3×8 countersunk | 3 | Shoulder-roll idler pin flange |
| M3×6 socket head | 12 | Wrist ears → horn plates (8), wrist-roll base → plate (4) |
| M3×30 socket head | 2 | Shoulder-yaw cartridge → upper arm, from the top, through the cartridge lugs |
| M3×16 socket head | 2 | Roll link → shoulder-yaw horn plate, from the yoke floor, down the deep counterbores |
| M2×6 self-tapping | ~28 | Horn arms into the horn pockets (4 per horn) |
| M2 heat-set inserts (M2×3, hole Ø3.2) | 12 | Horn clamps: shoulder pitch hub, shoulder yaw plate, elbow disc (4 each) |
| M2×6 countersunk | 12 | Horn clamps → inserts (4 per clamp) |

## Printing

- The 0.4 mm nozzle is fine. Use at least 4 walls; everything was designed with 1.6 mm walls.
- Print the fit tests in `fit_tests/` first: the two horn pocket tests and `micro_servo_ear_test.stl`. Drop a micro servo in from the open side with its ears on. The case top and the knob should go fully home against the plate, the ears should sit just under the blocks, and the M2 screws should line up with the ear holes.
- Bearing seats are bore = OD + 0.10 mm (a light press fit). The M3 insert holes are Ø4.0.
- Cartridges slide into their pockets with 0.25 mm clearance per side.
- The shoulder-yaw holder prints ring-down as before. The ear block at the spline end hangs over the horn cavity, so it needs a support under it (tree supports work). The wrist holders' ear blocks grow straight up out of the holder, so they need nothing extra.
- The cable channels in the cartridges print as short bridges over the flange, so no supports are needed.

## How each joint goes together

**Yoke joints (shoulder roll, wrist pitch, wrist yaw), loaded from the back**
1. Press heat inserts into the link's flange face, the horn plate (4) and, for shoulder roll only, the idler ear (3) and the 2 ear-screw holes at the spline end of the holder's step. On the wrists, the small hole next to the long end of the servo pocket gets no insert: it is the pilot for the M2 screw.
2. Wrists: put the servo in the cartridge, spline first, with its ears in the slots at each end, and screw both ears to the blocks from the back (M2×5 on the wrist pitch, M2×8 on the wrist yaw). Then slide cartridge + servo into the link from the back face. Shoulder roll: slide the cartridge in, drop the servo in and screw its 4 ears from underneath (M3×8 at the spline end, M3×10 at the far end). Either way the case top seats against the front ring. **Feed the lead into the cable channel at the spline end, round the bearing and out of the exit slot.**
3. Press the bearing into the cap. Lay the lead in the cap groove, then screw cap + cartridge flange to the link with the long screws (on the wrists, the M2×12 self-tapper goes in the corner next to the long end of the servo).
4. Screw the horn into the horn plate's pocket. Push it onto the spline with the plate flush in the front ring, then fit the centre screw.
5. Slide the yoke over. Screw through the drive ear into the plate inserts.
6. Push the idler pin through the other ear into the bearing.
   - Shoulder roll: 3 countersunk screws.
   - Wrists: press fit, plus a drop of CA glue if it's loose.

**Shoulder yaw: servo dropped into the upper arm, everything screwed from the top**

Parts in `actuators/shoulder_yaw/`: `cartridge`, `hornplate`, and the upper arm itself (`shoulder_yaw_link`, a print-oriented copy of `links/*_shoulder_yaw_link.stl`). There is no back cap any more: the floor of the upper-arm pocket does that job.

1. Press 2 M3 inserts into the pocket floor in the top of the upper arm, and 2 into the end face of the horn plate's hex key.
2. Put the servo in the cartridge, spline towards the big ring, sliding its ears up the slots at each end until the case top seats. Screw both ears to the blocks with M2×8 self-tapping screws, from the open end. Leave the lead hanging out of the spline end.
3. Lower the cartridge into the top of the upper arm, ring up, flush with the top face. The ear blocks go down the reliefs at each end of the pocket. Push the plug out through the opening in the side of the arm at the spline end.
4. From the top, fit 2× M3×30 down through the counterbored holes in the cartridge lugs (they sit just under the bearing seat) into the floor inserts.
5. Press the 6805 into the cartridge's top ring. Press 4 M2 inserts into the horn plate's face, glue the cross horn into the plate and screw the horn clamp on over it (4 × M2×6 countersunk). Push the plate through the bearing onto the spline and fit the centre screw through the key.
6. Offer the upper arm up to the roll link: the hex key goes into the socket in the bottom of the roll link.
7. From inside the yoke, drop 2× M3×16 down the counterbores in the yoke floor and screw them into the key's inserts with a long 2.5 mm hex key.

The arm hangs from the roll link through the horn plate and the 6805. The servo takes only the yaw torque. Checked on the assembled parts at yaw 0, ±60 and ±150: nothing touches. The cartridge lifts straight out of the upper arm and the key pulls straight out of the socket.

**Wrist roll, loaded from the front with a bearing cap**
1. Put the cartridge in the forearm end. Feed the servo's plug into the hole at the shaft end of the pocket and out through the side of the forearm, then push the servo in, bottom first, with its ears in the slots at each end. Screw both ears to the blocks under them from the front (M2×5).
2. Put the 6805 in the cap, then fit the horn plate and centre screw.
3. Screw cap + flange down. The screw next to the long end of the servo goes straight into the forearm (no insert): use an M3×12.
4. From inside the wrist-roll cup, fit 4× M3×6 through the base into the plate.

**Elbow, horn direct**
1. Put the cartridge in the lobe. Feed the servo's plug into the hole at the spline end of the pocket (the end away from the shoulder) and out through the side of the lobe, then put in the servo, bottom first, then the countersunk retaining ring.
2. Press 4 M2 inserts into the recess round the pocket on the inside of the elbow disc. Glue the horn into the pocket, then screw the horn clamp into the recess over it (4 × M2×6 countersunk), flush with the disc face.
3. Push the forearm onto the spline. Fit the centre screw through the small hole in the disc's outer face.

**Shoulder pitch**
1. Press 4 M2 inserts into the hub's face. Glue your horn into `shoulder_pitch_hornhub`, screw the horn clamp on over it (4 × M2×6 countersunk) and fit it to the torso servo with the centre screw through the middle.
2. Slide the pitch link's hex socket on and fit 2 radial M3×8 from the top and bottom.

## Things to check before the full print

- **Shoulder-yaw pocket floor.** The upper-arm pocket floor is about 2 mm thick over the elbow cavity (1.75 mm under the wire groove). It only carries the servo, but print the upper arm with solid floors (at least 6 top layers).
- **Shoulder-yaw bearing.** As in the original design, the 6805 is held in the cartridge ring by its press fit. If yours is loose, a drop of retaining compound or CA on the outer ring.

- **Shoulder pitch hub.** The hub assumes the torso servo's horn sits about 2 mm inboard of the pitch link face (y ≈ −2 in the G1 frame). That is a best reading of the shoulder-block pocket, so check it against your torso.
- **Elbow and shoulder pitch have no extra support bearing.** They are single-sided (cantilever) joints. The servo's own ball bearings carry the side load, which is small.
- **Servo lead exits.** The channels are sized for a flat 3-wire lead about 4.5 × 1.4 mm (standard) or 3.6 × 1.1 mm (micro). A servo with a large rubber grommet where the lead leaves the case may need the grommet trimmed.
- **Shoulder roll ear holes.** The screw positions assume the usual standard-servo pattern, 49.5 × 10 mm. Check yours; it is `hole_pitch` / `hole_across` in `ROLL` at the top of `tools/arm_fixes/servo_mounts.py`.
- **Micro servo ears.** Print `fit_tests/micro_servo_ear_test.stl` and try your servo in it. If the ears catch, change `EAR_OUT` (how far the slot runs past each end of the body), `EAR_TOP` / `EAR_BOT` (where the slot ends, from the case top) at the top of `tools/arm_fixes/ear_slots.py` and re-run it (see below). The wall between the wrist slot and the M2 pilot hole is about 0.9 mm, so print the wrist pitch link with at least 4 walls.
- **Ears.** The wrist-roll and wrist-yaw links were thin 1.5 mm shells. Their ears are thickened inward, which can't be seen from outside, so they can hold the plate screws and the idler pin.

## Changing the horn pockets, cable channels or reinforcement

`tools/arm_fixes/` holds the script that made these edits. It cuts the pockets and channels into the previous release of the arm STLs (git commit `e712c40`):

```
cd tools/arm_fixes
g++ -O3 -shared -fPIC -o libgeom.so geom.cpp            # SDF voxeliser + QEM decimation
git -C ../.. worktree add /tmp/openg1_e712c40 e712c40    # the arm STLs before this change
export ARMS_SRC=/tmp/openg1_e712c40/STL/arms
export ARMS_OUT=$PWD/out
python jobs.py              # everything; or e.g. `python jobs.py plate` / `cable` / `elbowlink` / `fittest`
python sweep2.py left; python sweep2.py right   # pitch-side sweep about the roll axis (real roll range)
python newyaw.py horn|cart|yaw|roll left|right   # shoulder yaw moved into the upper arm, roll link made solid
python check3.py left       # clashes at several yaw angles, insertion paths, elbow parts
```

It needs numpy, scipy and scikit-image. The horn sizes are in `HORN` and the cable channel sizes are in `WIRE`, both at the top of `jobs.py`. The reinforcement thickness, clearance and roll range are at the top of `reinforce.py`. Copy the results from `out/` over `STL/arms/`.

The micro-servo ear slots were added last, with exact mesh booleans on the release before them (git commit `6736555`), so nothing else on those parts moved:

```
cd tools/arm_fixes
git -C ../.. worktree add /tmp/openg1_6736555 6736555    # the arm STLs before the ear slots
export ARMS_SRC=/tmp/openg1_6736555/STL/arms
export ARMS_OUT=$PWD/out_ears
python ear_slots.py          # 4 micro cartridges (+ shoulder-yaw ear screw blocks) + 3 links per side, and fit_tests/micro_servo_ear_test.stl
python ear_slots.py check    # servo with ears (32.2/32.5/33 mm) at home and sliding in; walls round every new cut
```

It needs numpy, trimesh and manifold3d. The slot sizes (`EAR_OUT`, `EAR_TOP`, `EAR_BOT`), the servo model (`SERVO`) and the shoulder-yaw ear blocks (`YAW_EAR`: hole pitch, pilot size, block heights) are at the top of `ear_slots.py`. Copy the results from `out_ears/` over `STL/arms/`.

Then `servo_mounts.py`, on top of that result (it reads `STL/arms`, so copy `out_ears/` over first): the shoulder-roll ear screws and cable hole, the cut-back lips in front of the flanged holders, the wrist knob pockets and the wrist ear blocks.

```
python servo_mounts.py         # writes out_mounts/
python servo_mounts.py check   # micro servo with ears + knob at home and sliding in; holders sliding into their links
```

The sizes are at the top of `servo_mounts.py` (`ROLL`, `KNOB`, `MICRO_EAR`). Copy the results from `out_mounts/` over `STL/arms/`.

Then `horn_clamps.py`, on top of that (run it on the release before this change, git commit `7aa2f41`): the M2 insert holes in the shoulder pitch hub, the shoulder yaw plate and the elbow disc, the recess in the elbow disc, and the three part-B clamps.

```
git -C ../.. worktree add /tmp/openg1_7aa2f41 7aa2f41
python horn_clamps.py /tmp/openg1_7aa2f41/STL/arms out_clamps
```

It needs numpy, trimesh and manifold3d. Clamp sizes, insert holes and screw radii are at the top of `horn_clamps.py` (`HUB`, `YAW`, `ELB`, `INSERT`). Copy the STLs from `out_clamps/` over `STL/arms/`. The clamps are already in `arm_assembly.scad` (yellow).

Then `ear_reach.py` (on the release before it, git commit `7aa2f41`; it only touches the wrist pitch and wrist roll holders): the screw blocks trimmed 3.2 mm on the ear side so servos with their ears nearer the case top go fully home.

```
python ear_reach.py /tmp/openg1_7aa2f41/STL/arms out_ears2
python ear_reach.py check ../../STL/arms    # a 33 mm ear at every height it can now reach, against holder and link
```

`TRIM` at the top of `ear_reach.py` sets how much comes off. Copy the results from `out_ears2/` over `STL/arms/`.

Then `elbow_cable.py` (on the current `STL/arms`): the plug-sized lead holes for the elbow servo (out of the upper-arm lobe) and the wrist roll servo (out of the forearm, from the shaft end of the servo). Add `elbow` or `wrist_roll` to do just one.

```
python elbow_cable.py ../../STL/arms out_elbow_cable
python elbow_cable.py check ../../STL/arms   # hole paths clear; forearm / wrist roll link clearance over their ranges
```

The hole sizes and positions are in `JOINTS` at the top of `elbow_cable.py`. Copy the results from `out_elbow_cable/` over `STL/arms/`.

Then `yaw_cable_side.py` (on the current `STL/arms`): the shoulder yaw lead opening in the upper arm moved from the far end of the servo to the spline end; the old opening is filled flush with the outside.

```
python yaw_cable_side.py ../../STL/arms out_yaw_cable
python yaw_cable_side.py check ../../STL/arms
```

Run it once only: it fills the opening at the far end and cuts the one at the spline end. Sizes are at the top (`OPEN`, `OLD`, `NEW`). Copy the results from `out_yaw_cable/` over `STL/arms/`.

Then `roll_screws.py` (on the current `STL/arms`): the two counterbores in the shoulder roll yoke floor taken down to 10.6 mm above the yaw key socket, so the roll-to-yaw screws are M3×16 instead of M3×50.

```
python roll_screws.py ../../STL/arms out_roll_screws
```

The seat height and screw length are at the top (`SEAT_Z`, `SCREW`). Copy the results from `out_roll_screws/` over `STL/arms/`.
