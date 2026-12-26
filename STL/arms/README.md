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

![Elbow lead slot down to the exit hole](../../Assets/elbow_lead_channel.png)

![Wrist roll servo lead exit](../../Assets/wrist_roll_cable_exit.png)

## Servos, following the G1 layout

| Joint | Servo goes in | Servo | Notes |
|---|---|---|---|
| Shoulder pitch | Torso shoulder block (your existing pocket) | Standard 40×20 | The arm side is `shoulder_pitch_hornhub` plus a hex socket in the pitch link. |
| Shoulder roll | Pitch link | **Standard 40×20, 35 kg·cm** (DS3235) | Yoke: horn plate in the front ear, **6803** on the back. |
| Shoulder yaw | Top of the upper arm (yaw link) | **Micro 23×12, TowerPro MG92B** (holder sized for it) | **6803** in the cartridge's top ring around the horn plate's journal. The horn plate keys up into a hex socket in the bottom of the roll link. |
| Elbow | Upper-arm (yaw-link) lobe | Standard 40×20 (DS3218 / DS3235) | Horn glued into the horn hub, which the elbow disc screws onto. |
| Wrist roll | Forearm end | Micro 23×12 (MG90S / MG92B) | **6803** in the cap, on the horn plate's Ø17 journal; the wrist link clamps its inner ring. |
| Wrist pitch | Wrist-pitch link, lobe 1 | Micro 23×12 | Yoke: horn plate in the front ear, **6803** on the back. |
| Wrist yaw | Wrist-pitch link, lobe 2 | Micro 23×12 | Yoke: horn plate in the front ear, **6803** on the back. |

A standard 40×20 servo only fits coaxially at the shoulder roll and the elbow. Its spline is about 10 mm from one end, so it sweeps a radius of about 32 mm. The shoulder-yaw cylinder (Ø48), the forearm (about Ø56) and the wrist lobes are too small for that.

**The micro servos keep their mounting ears.** Each micro holder (shoulder yaw, wrist roll, wrist pitch, wrist yaw) has a slot at both ends of the servo pocket for the ears. The slot runs from the end the servo goes in to just past the ears, so the servo slides in with its ears on, and its case top still seats on the same face as before, so the spline hasn't moved. Where the ears reach past the holder wall, the link that holds it has a matching relief about 3 mm deep. Both ears are screwed to the holder on every micro joint: there is a block just past each ear with a 1.6 mm pilot over the ear's mounting hole (27.8 mm apart) for an **M2×8 self-tapping** screw. The blocks sit 0.1 mm off the ears, so the case top is still what locates the servo and the screws just pull the ears snug. On the wrists the link relief the ears slide down now runs on past the blocks.

The top of a micro servo isn't just the round gear boss: there is a small knob beside it, towards the middle of the case. The wrist pitch and wrist yaw holders now have a pocket for it (up to Ø6.4, 4 mm tall, centred 7 mm from the spline). The wrist roll and shoulder yaw holders already had room for it.

The slots take a normal 23×12 micro servo ear (MG90S, MG92B, SG90): up to 33 mm tip to tip, with the tab's top face about 4.3 mm below the case top.

**Wrist pitch and wrist roll: ears closer to the case top.** Some micro servos have their ears nearer the top of the case. In these two holders the ears then landed on the screw blocks before the servo was home, so the servo stood proud and the cap wouldn't close. The blocks are now 3.2 mm thinner on the side the ears bear on, so the ears can sit anywhere from 4.3 mm down to 1.0 mm below the case top. The case top still seats on the same face, so the spline, horn plate and cap haven't moved. On the wrist pitch holder the block undersides went from z 19.4 to 22.6 and the pilot in the long block was deepened; on the wrist roll holder the block faces went from z 7.8 to 11.0. The links already had ear relief over that range, so they don't change. Use **M2×5** self-tappers for the ears on these two holders (3 mm of block left to bite into). If your ears end up short of the blocks, tighten the screws only until they're snug, or pack the gap with a washer, so the ears aren't bent.

![Wrist ear blocks trimmed](../../Assets/wrist_ear_blocks_trimmed.png)

**Wrist pitch and wrist roll: room for a taller servo body.** If the servo case is also a little taller (top to bottom) than an MG90S, its bottom stands out past where the holder ends:
- **Wrist pitch:** the case top still seats on the front ring, so the bottom comes out of the back of the holder onto the cap. The cap now has a recess the shape of the servo (+0.2 mm), 2.0 mm deep, down to the top of the 6803 bearing; this removes the lip and the bridge over the cable tunnel under the servo's far end. The bearing seat is untouched. The bottom of the case can now come up to 2.4 mm further out than an MG90S and still clear the bearing and idler pin by 0.5 mm.
- **Wrist roll:** the holder's floor is cut out under the servo (servo shape + 0.1 mm), so the case sinks in until it rests on the forearm, 2.7 mm deeper than before, and its top no longer stands proud at the front. The lead hole at the shaft end is 2.6 mm taller (11 × 8.6 mm) to match.

![Room for a taller wrist servo](../../Assets/wrist_servo_recess.png)

**Wrist roll: lip under the 6805, so the wrist can't fall out.** The 6805 was pressed into the cap from below (the wrist side) up against a ledge, with nothing under it, so the hand's weight pulled the horn plate, the bearing and the whole wrist out of the cap. Now:
- **Cap:** a 1.6 mm lip under the bearing's outer ring, with a Ø32.6 hole: smaller than the bearing (Ø37) but 1.9 mm clear of the turning inner ring. The ledge above the bearing is gone, so the seat (same Ø37.1, light press fit) runs right through and the **bearing goes in from the top** (the face against the holder), down onto the lip.
- The bearing can't come back up either: the horn plate's shoulder sits 0.2 mm above its inner ring, so it's trapped between the lip and the plate.
- **Wrist roll link:** the lip hangs 2.55 mm below where the cap used to end, so the top of the link (which turns under it) has a matching groove, 0.4 mm clear all round. Both copies of the link are changed (`links/` and the print copy in `actuators/wrist_roll/`).
- Checked: bearing, cap, horn plate, holder, forearm and wrist roll link don't touch, and the bearing drops straight in from the top.
- **Printing:** the lip is on the face the cap used to print on, so the cap file is turned over. It now prints on its flat top face, with the lip as the last layers: a 2.25 mm ring overhanging into the bore. It usually prints fine; if yours droops, add supports on the build plate only, inside the bore. `arm_assembly.scad` is updated to match.

Reprint the wrist roll cap and the wrist roll link.

![Wrist roll: lip under the bearing](../../Assets/wrist_roll_bearing_lip.png)

**Wrist roll: rebuilt round a 6803.** The wrist roll had the only 6805 in the arm. The horn plate's Ø24.95 journal was loose in it, and nothing held the plate on the wrist side. It now uses a **6803-2RS (17×26×5)**, the same bearing as the yokes and the shoulder yaw. The servo, its holder and the horn pocket haven't moved. Now:
- **Cap:**
  - The Ø37.1 seat is filled and a **Ø26.1 × 5 seat** cut for the 6803.
  - It sits on a 1.6 mm lip with a Ø21.2 hole, the same as the shoulder yaw ledge. The lip carries the outer ring and clears the turning inner ring by 0.7 mm.
  - The bearing still goes in from the top (the holder side). The cap still prints on its flat top face, with the lip as the last layers: a 2.45 mm overhang into the bore.
- **Horn plate:**
  - **Head:** above the bearing, Ø25 with the same horn pocket. It sits on the inner ring and is 0.3 mm clear of the outer ring.
  - **Journal:** below the head, a **Ø17.1 journal** goes through the bearing as a push fit. It stops 0.1 mm short of the bearing's far face.
  - **Inserts:** the old M3 insert holes are filled. **4 new M3 inserts** (Ø4.0 × 4.4) go into the journal end, 5.5 mm from the centre, between the horn arms. That leaves 1.0 mm of plastic to the journal's outside and to the centre hole, so **press the inserts in before the bearing goes on**. If the journal bulges, sand it back.
  - **Printing:** the file is turned over to print on its servo face. The horn slots and hub open onto the bed, and the pocket floor bridges over them.
- **Wrist roll link:**
  - Its face is cut back to a **Ø19.8 boss** that presses on the bearing's inner ring from below.
  - An annular groove round the boss clears the new lip by 0.4 mm.
  - The old M3 holes are filled. 4 new holes, matching the inserts, have 3 mm of link under the head and Ø6.0 counterbores from the cup. **Use M3×6** socket heads (3 mm into the inserts).
  - Both copies of the link are changed (`links/` and the print copy in `actuators/wrist_roll/`).
- **Load path:**
  - The link's 4 screws clamp the inner ring between the link's boss and the plate's head, so the plate, bearing and wrist link are one unit.
  - The hand's weight goes link → screws → plate head → inner ring → 6803 → lip → cap. Side loads go into the bearing, and the servo only turns the joint.
  - The horn can't be pulled off the spline: the plate can't move away from the servo. Still fit the centre screw.
- **Horn screws:** under the horn arms there is 6.2 mm of plate inside 8.5 mm from the centre, but only 1.0 mm further out. Screw the horn through its holes within 8 mm of the centre (M2×6), and glue it.
- **Checked:**
  - Over the whole ±113° range, on both sides, nothing touches: cap, holder, forearm, the 6803's outer ring, the plate, the wrist link and the turning inner ring.
  - The journal overlaps the bearing bore only by the intended 0.05 mm a side.
  - The horn pocket is identical to before.
  - The link still clears the wrist pitch holder, cap and horn plate.

Reprint the wrist roll cap, horn plate and wrist roll link. The 6805 is no longer used.

![Wrist roll rebuilt round a 6803](../../Assets/wrist_roll_6803.png)

Check your servo on `fit_tests/micro_servo_ear_test.stl` first. The standard servos keep their ears too (the DS32xx ears are aluminium).

Two flange screws sat right where an ear has to pass, so they changed (same holes in the cap and the cartridge flange):
- **Wrist pitch and wrist yaw:** the screw at the corner next to the long end of the servo is now an **M2×12 self-tapping** screw into a 1.6 mm pilot hole in the link (no insert). It goes through the old M3 clearance holes.
- **Wrist roll:** the screw next to the long end of the servo is now an **M3×12 screw tapped straight into the forearm** (2.5 mm pilot hole, no insert).

![Micro servo ear slots](../../Assets/micro_servo_ear_slots.png)

**Shoulder yaw: ears screwed to the holder, lead out of the spline end.** The yaw holder has a block at each end, just above the ears, filling the ear reliefs in the upper arm. Each block has a 1.6 mm pilot over the ear's mounting hole (27.8 mm apart) for an M2 self-tapping screw (M2×5 since the MG92B rebuild below), put in from the open end before the holder goes into the arm. The blocks sit just above the ears, so the screws pull the ears up snug.

The servo lead comes out of the spline end of the case, low down. The holder is open at both ends below the ear blocks, and the upper arm has an opening at the spline end that goes straight out through its side (12 mm wide and 7.2 mm tall, big enough for the plug). It used to be at the other end; that opening is filled back in flush with the outside of the arm. Nothing on the roll link comes within 14 mm of the new opening over the full ±150° of yaw. The floor groove under the servo isn't used any more.

![Shoulder yaw lead opening moved to the spline end](../../Assets/shoulder_yaw_cable_exit.png)

![Shoulder yaw ear screws and cable exit](../../Assets/shoulder_yaw_ear_screws.png)

**Shoulder yaw rebuilt for a 6803 and an MG92B (holder and horn plate only).** With a TowerPro MG92B the old holder didn't work: the MG92B is about 2.6 mm taller than an MG90S, its ears sit about 1.7 mm nearer the shaft and span 35 mm, so the servo couldn't seat, its bottom reached the arm's pocket floor and the upper arm ended up hanging below the roll link. The upper arm and the roll link are unchanged; only these changed:
- **Holder:** the 6805 seat is filled and replaced by a **6803-2RS** seat (Ø26.1 × 5, flush with the top of the arm) on a ledge with a Ø21.2 hole. Two Ø6.2 holes go down through the ring to the M3×30 counterbores, so those screws still go in from the top (before the bearing). For the MG92B the case-top seat is 1.8 mm higher, the ear blocks are cut back on the ear side (undersides from z 18.2 to 14.6) with the ear slots carried up to match, and the shorter M2 pilot is deepened; use **M2×5** for the ears.
- **Horn plate, now two parts.** Part A (`hornplate`) is the same hex key in the same roll-link socket, with the same M3 inserts and M3×16 screws, plus a Ø17 journal that the 6803's inner ring presses onto (the two old radial nut slots in the key are filled). Part B (`horn_cup`) is a Ø20.4 × 2.2 mm ring under the bearing with the micro horn's outline cut through it (same horn pocket as before, arms trimmed to 9 mm from the centre and turned so the screws miss them). Its top face carries the bearing's inner ring, so the arm hangs off the 6803, not the servo, and the horn only has to pass torque; that's why the shoulder yaw no longer has a horn clamp. Parts A and B are screwed together with **2 × M2×12** from the key end face (counterbored). (Part B has since been replaced by the horn hub, see below.)
- The horn face is now 1.8 mm nearer the shoulder, so a 25.3 mm MG92B clears the arm's pocket floor by about 0.3 mm. Checked against the assembled parts: holder, both horn-plate parts, bearing, roll link and an MG92B body don't touch, except the MG92B's ear tips: at 35 mm across they reach 0.7 mm into the arm at the shaft end and 0.2 mm at the other end. **Trim about 1 mm off each ear tip** (the upper arm isn't changed).

![Shoulder yaw rebuilt for a 6803 and an MG92B](../../Assets/shoulder_yaw_6803.png)

**Shoulder yaw: horn hub with a back.** The horn cup had the horn's outline cut right through it, so nothing held the horn from the servo side, its arms were only 2.2 mm deep in a thin ring, and 2 small screws held the ring on; under load the horn twisted out. The holder, the 6803 and part A's journal are unchanged. Part B is now a **horn hub** (`horn_hub`):
- Same Ø20.4 as the cup (it still goes through the holder's ledge hole and carries the 6803's inner ring), but 3.7 mm thick: the horn's arms sit in 2.2 mm grooves on its top (same horn outline, arms trimmed to 9 mm) on a **1.5 mm solid back**. The middle of the back is open (Ø9.2) for the horn's boss to go down onto the spline. The back ends 3.5 mm above the servo's case top.
- So the horn's arms are clamped between the end of part A's journal (the top) and the hub's back, instead of hanging in a cut-out.
- Part A (`hornplate`) gets **2 pegs** (Ø2 × 1.8 mm) on the end of its journal, between the horn arms, that drop into sockets in the hub, so the twist goes horn → hub → pegs → key, not only through the screws. Two more screws won't fit: the key's M3 inserts are in the way. A and B were first held by 2 × M2×12 self-tapping into the hub; they are now **2 × M2×8 into M2 heat-set inserts** in the hub (see below). There is 1.2 mm of plastic round the peg sockets.
- Checked: the hub turns clear of the holder at any angle (0.3 mm all round), doesn't touch the bearing or the servo, and part A is unchanged apart from the pegs.

Reprint part A and the hub; delete `*_shoulder_yaw_horn_cup.stl`.

![Shoulder yaw horn hub, before and after](../../Assets/shoulder_yaw_horn_hub.png)

**Shoulder yaw: M2×8 into heat-set inserts in the hub.** With the old 2 mm counterbores in part A, an M2×8 stopped 2 mm short of the hub. Now:
- **Part A:** the old holes are filled and new ones cut 0.5 mm further out (7.0 mm from the centre, same angles, between the horn arms): Ø2.1 clearance right through, and a Ø4.2 counterbore 6.2 mm deep from the key end face (it was 2.0). The head sits 5.75 mm from the hub, so an **M2×8** goes 2.25 mm into the insert. The counterbore stays inside the hex key, below the journal the 6803 presses onto.
- **Hub (part B):** the old pilots are filled, and each screw gets a **Ø3.2 × 3.2 mm hole for an M2 × 3 heat-set insert**, pressed in from the face with the horn grooves (the face that meets part A).
- The screws have to pass through part A's Ø17 journal, so they can't sit further out than this, and at that radius the hub's land between two horn arms is only about 4 mm wide. That leaves **0.47 mm of hub between each insert hole and the horn groove next to it** (0.8 mm to the hole in the middle of the back, 1.6 mm to the outside), and 0.45 mm between part A's clearance hole and the journal surface. Press the inserts in slowly with the iron just hot enough, and push each insert flush. Then check the horn still drops into its grooves before gluing; if the groove wall has bulged, shave it back with a knife.
- Nothing else changed: the pegs, the horn grooves, the outside of both parts, and the key's M3 inserts (2.4 mm from the new counterbores).

Reprint part A (`hornplate`) and the hub (`horn_hub`).

![Shoulder yaw hub: M2x8 into inserts](../../Assets/shoulder_yaw_hub_inserts.png)

**Shoulder yaw: pegs removed, screws further into the hub.** The 2 pegs on the end of part A's journal didn't fit, so:
- **Part A:** the pegs are cut off flush with the journal end. The 2 counterbores now go **6.85 mm** deep (they were 6.2), so an **M2×8** goes **2.9 mm into the hub's 3 mm insert** (it was 2.25). The head's outer edge is then 0.1 mm below the 6803's inner ring, which turns with part A, so nothing rubs. The counterbore breaks 0.25 mm into the foot of the journal beside the key, below where the bearing sits.
- **Hub:** the 2 peg sockets are filled. The insert holes and horn grooves are unchanged.
- The twist now goes horn → hub → the 2 screws and the glue to part A.

Reprint part A (`hornplate`) and the hub (`horn_hub`).

![Shoulder yaw: pegs removed, screws deeper](../../Assets/shoulder_yaw_hub_nopegs.png)


**Shoulder roll: ear screws and cable.** The standard servo's 4 ear holes (49.5 × 10 mm) each get a screw from underneath, through the ear and up into the step the ears sit against:
- the two at the spline end go into **M3 heat-set inserts** in the holder (M3×8);
- the two at the far end go through 3.4 mm holes in the holder's thin top tab and tap straight into the shoulder pitch link (2.5 mm pilots, M3×10). An insert there would leave only 0.5 mm of wall.

**Shoulder roll: deeper ear screw holes.** The screws ran out of hole before they were fully in, so their heads stood 1–2 mm proud of the ears. Now, measured from the step the ears sit against:
- **Spline end (into the M3 inserts in the holder):** the insert hole is still Ø4.0 × 6.05 mm, but it now carries on at Ø3.3 for the screw tip, to 7.9 mm deep. That leaves 0.6 mm of holder in front of the horn plate, which turns right behind it, so the hole can't go through. An **M3×10** now goes fully home through an ear up to 2.1 mm thick (M3×8 still fits).
- **Far end (tapped into the shoulder pitch link):** the 2.5 mm pilot in the link is 3 mm deeper, 11.4 mm from the step, so up to an **M3×12** goes fully home.
- Nothing else on the holder or the link changed; there is at least 4.7 mm of holder round the deeper spline-end holes. Reprint the shoulder roll holder (`cartridge`) and the shoulder pitch link.

![Shoulder roll ear screw holes deeper](../../Assets/shoulder_roll_ear_screws_deeper.png)

**Shoulder roll: nuts on the far-end ear screws.** The two far-end ear screws now go into **M3 nuts** in the shoulder pitch link instead of tapping into the plastic:
- Each has a hex nut pocket (5.7 mm across flats, 2.75 mm deep) in the link, sitting right on top of the holder's thin tab, so the nut bears on the tab and clamps the ear to it. Above the nut the hole is opened to Ø3.3, so the screw passes freely.
- The screw is only 2.5 mm from the face of the link's holder pocket, so the pocket runs out into that face as a slot. Slide the nut in sideways, flat towards the holder, before the holder goes in; the holder's wall then sits in front of the slot and stops the nut falling out. Where the nut's flat sits, the holder's wall has a 0.2 mm relief, so it can't pinch the nut.
- There is at least 3.4 mm of link round each pocket and slot. Use **M3×8** (or M3×10). Reprint the shoulder pitch link and the shoulder roll holder.

![Shoulder roll far-end ear nuts](../../Assets/shoulder_roll_ear_nuts.png)

**Shoulder roll: lead hole at the shaft end.** The servo's lead comes out of the shaft (spline) end of the case, as on the elbow and shoulder yaw, but the lead hole in the shoulder pitch link was at the other end. Now:
- The old 11 × 6 mm hole at the far end is filled back in, flush with the outside of the link.
- A new 11 × 6 mm hole (rounded corners) goes from the shaft end of the servo pocket straight out through the holder's end wall and the round end of the pitch link, about 20 mm, big enough for the 3-pin plug. It is 13.5–19.5 mm up from the servo's bottom. There is an 8 mm gap between the end of the servo case and the pocket wall at that end, so the lead turns up in it to the hole.
- Under the hole is the insert for the flange screw at that end, with 3 mm of link between them.
- The hole comes out inside the roll link's fork. Over the full roll range the roll link stays at least 6 mm from it (about 8 mm with the arm straight down), so leave a little slack in the lead there and run it round the outside of the pitch link.
- The holder still slides in from the back without touching the link. The old hole through the holder's far end wall is left; it is inside the link. Reprint the shoulder pitch link and the shoulder roll holder.

The old route (in at the spline end, round the bearing, along the cap) still exists but isn't needed.

![Shoulder roll lead hole moved to the shaft end](../../Assets/shoulder_roll_lead_shaft_end.png)

**Shoulder roll: cap 2 mm thinner.** The cap was 8.75 mm thick: a 5 mm seat for the 6803 idler bearing, open on the outer face, and a 3.75 mm plate behind it. The holder's flange sits on the cap's inner face, so that face stays where it is. Now:
- 2 mm is cut off the **outer face** (the one towards the roll link's back ear), so the cap is **6.75 mm** and about 4.3 cm³ lighter (18.3 → 14.0 cm³).
- The bearing seat (same Ø26.1 × 5) moves 2 mm in with it, so the plate behind the bearing is now 1.75 mm. The hole in that plate, which clears the bearing's inner ring, is unchanged, so the outer ring still sits on a ledge.
- The 4 flange screw counterbores are 2 mm shallower but still end at the same place, so the screws are the same length.
- The **idler pin is 2 mm longer** at its tip, so it still goes 4.7 mm into the bearing, as before. It now ends 2 mm short of the holder. Its flange and the 3 countersunk screws are unchanged.
- The cap's outer face is now 2 mm below the pitch link's back face, so the gap to the roll link's back ear goes from 0.15 mm to 2.15 mm. Checked: bearing, pin, cap, holder, pitch link and roll link don't touch.
- The file keeps its frame, so the assembly is unchanged. The cap now starts 2 mm above z 0 in its file; the slicer drops it onto the bed, and it prints the same way up as before.

Reprint the shoulder roll cap and the idler pin.

![Shoulder roll cap 2 mm thinner](../../Assets/shoulder_roll_cap_thinner.png)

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
| Standard | Ø18.0 | 10.6 → 8.4 mm | 3.0 mm (elbow: grooves in the horn hub) | shoulder roll plate, shoulder pitch hub, elbow disc |
| Micro | Ø8.0 | 6.0 → 4.6 mm | 2.2 mm (wrist pitch and wrist roll: 4.2) | shoulder yaw, wrist roll, wrist pitch, wrist yaw plates |

- The pocket has a **round hub**, because real horns have a round hub that is wider than the arms.
- On the horn plates and the shoulder pitch hub, the **arm slots run out through the rim**. Horn arms of any length drop in, so cross horns with two long and two short arms fit too.
- On the elbow, the horn sits in the grooves of the horn hub, which stop at a radius of 19.8 mm. Snip anything longer.
- On the wrist pitch and wrist yaw plates, the horn sits inside the cartridge's front ring. **Snip arm tips longer than 12.5 mm from the centre.**
- **Wrist pitch and wrist roll: horn pocket 2 mm deeper.** The MG92B's spline stands about 2 mm further out of the case than an MG90S's, so with the horn pushed fully on, these two plates stood about 2 mm proud. The horn pocket (same hub and arm outline) now goes 2 mm further into the plate, so the horn sits deeper and the plate stays where it was. The outside of the plate, the islands between the arms with the M3 inserts under them (1.4 mm of wall to the pocket), the centre hole and the wrist roll plate's shoulder on the 6805 are unchanged. That leaves 3.3 mm under the horn on the wrist pitch plate (use **M2×4** horn screws there, or glue, so the tips don't come out of the face the yoke ear sits on) and 4.8 mm on the wrist roll plate. On the wrist roll plate the extra depth stops 11 mm from the centre so the bearing journal stays whole: **trim the wrist roll horn arms to 11 mm from the centre.**
- Fix each horn with 4 × M2×6 self-tapping screws through its arm holes into the plate, or glue it in.
- **Print `fit_tests/horn_pocket_test_std.stl` and `horn_pocket_test_micro.stl` first.** If a horn is tight or very loose, change `HORN` in `tools/arm_fixes/jobs.py` and re-run it (see below).

![Wrist pitch and wrist roll horn pockets 2 mm deeper](../../Assets/wrist_horn_pocket_deeper.png)

### Horn clamps (part B) on the load-bearing joints

Where the arm's weight hangs off the horn, a glued horn isn't enough, so two connections are screwed: the **shoulder pitch hub** (torso → arm) gets a screw-on clamp ring, and the **elbow** (forearm) a horn hub that the elbow disc is screwed to (see below). The shoulder roll plate is held by the roll yoke, the wrists sit in brackets, and the shoulder yaw now hangs off its 6803 through the horn hub (see the shoulder yaw rebuild above), so they don't need one.

- **Part A** is the existing part, unchanged apart from **4 holes for M2 heat-set inserts** (Ø3.2, 4.6 deep), between the horn arms. The pocket and its hub are exactly as before. (The elbow first got a clamp like this too; it is now the horn hub described below.)
- **Part B** (`*_horn_clamp.stl`) is a flat ring that screws down over the horn arms with 4 × **M2×6 countersunk** screws into the inserts, so the horn is trapped between A and B. Glue the horn into part A as before as well. The horn's boss and the servo spline go through the hole in the middle, and the servo's centre screw goes in through the middle as before.

| Joint | Part B | Thickness | Hole in the middle | Room left |
|---|---|---|---|---|
| Shoulder pitch | `shoulder_pitch/*_shoulder_pitch_horn_clamp.stl`, Ø39.8 | 2.0 mm | Ø18.4 | 6 mm to the torso shoulder block |

The countersunk heads finish flush. Print part B flat, countersinks up.

**Elbow: horn hub.** With a clamp over the horn, the horn's flat face sat 7.7 mm from the servo's case top (retaining ring 2.0, gap 0.5, clamp 2.16, horn arms 3.0), so the spline didn't reach far enough into the horn. Now the elbow has a horn hub instead of a clamp:
- **Horn hub** (`elbow/*_elbow_horn_hub.stl`): a Ø42.4 × 6.0 mm disc. Its servo-side face has 3 mm grooves the cross horn's arms drop into (same arm outline as the old disc pocket, arms to 19.8 mm), with a 3 mm solid floor behind the arms. The middle is open right through (Ø18.4), so the horn's geared hub passes through the hub and the servo's spline goes straight into the horn from the servo side. 4 **M3 heat-set inserts** (hole Ø4.0, 4.5 deep, short M3×4 inserts) go into its back face, between the horn arms.
- **Elbow disc:** the old horn pocket and clamp recess are now one round recess (Ø42.8, 6.0 mm deep) that the hub sits in, with a Ø18.8 × 3 mm pocket behind the middle, so the horn's gear can stick up to 6 mm out past its arms. There is at least 4.3 mm of disc behind that pocket. 4 M3 clearance holes go from the outside of the disc into the hub's inserts, counterbored so every screw is an **M3×8** (3.5 mm of disc under each head). There is at least 3.9 mm of disc behind the hub. The centre hole and the outside of the disc are unchanged.
- The horn's arms now end flush with the hub and the disc face, **2.16 mm nearer the servo** than the old pocket floor (5.5 mm from the case top), with the hub behind them. The retaining ring and holder are unchanged, and the gap from the disc face to the ring is the same as before.

If the horn now goes further onto the spline than you need and the disc touches the retaining ring, put a thin washer over the spline under the horn (about 0.5 mm, hole Ø6.2).

![Elbow horn hub, horn 2.16 mm nearer the servo](../../Assets/elbow_horn_hub.png)

![Horn clamps as first made (the shoulder yaw clamp is no longer used, and the elbow clamp is now the horn hub)](../../Assets/arm_horn_clamps.png)

## Cables

The cable routing below assumes a servo's lead comes out of the **spline end** of the case, low down next to the bottom cover. The elbow, shoulder roll, shoulder yaw and wrist roll have their own plug-sized holes at the spline end instead (see the table). Each cartridge has a channel from there to the cable exit slot at the far end. From the exit slot, a 6 mm channel in the link runs toward the torso:
- roll → straight out of the round end of the shoulder pitch link at the servo's shaft end, into the roll link's fork (see above)
- yaw → straight out of the side of the upper arm at the servo's spline end, through an opening the servo plug fits through, then up the outside to the roll yoke
- elbow → straight out of the upper-arm lobe at the servo's spline end, the end facing away from the shoulder (see below)
- wrist roll → straight out of the side of the forearm's wrist end, from the shaft end of the servo, opposite the old 6 mm channel (see below)
- wrist pitch and yaw → inside the wrist cup and under the neck

| Joint | Cable path inside the cartridge |
|---|---|
| Shoulder roll | The lead leaves the shaft end of the servo, low down, turns up in the 8 mm gap at that end of the pocket and goes straight out through an 11 × 6 mm hole in the holder's end wall and the round end of the shoulder pitch link. (The old hole at the far end is filled in. The older route, round the 6803 bearing and along the cap groove, is still there.) |
| Wrist pitch, wrist yaw | The lead goes into a short tunnel in the spline-end wall, which has a 0.6 mm floor over the bearing bore. It runs round the 6803 in a 4.2 × 3 mm channel, then along a 1.6 mm groove in the cap to the exit slot. |
| Shoulder yaw | The lead leaves the spline end of the servo, low down. The holder is open at that end, and a 12 × 7.2 mm opening in the upper arm at the same end goes straight out through its side, big enough to pass a standard 3-pin servo plug, so the plug doesn't have to be cut off. (The old opening at the other end is filled in.) |
| Elbow | The lead leaves the spline end of the servo, the end facing away from the shoulder, low down next to the bottom cover. An 11 × 6 mm hole (rounded corners) goes from that end of the servo pocket straight out along the servo, through the holder's end wall and the upper-arm lobe (about 21 mm), so the lead and its 3-pin plug push straight out. The forearm stays at least 14 mm clear of where it comes out over the whole elbow range. A 9 mm wide slot runs down the pocket's end wall from the open top to that hole, 4.4 mm deep (through the holder's 1.6 mm wall and 2.5 mm into the lobe), so the lead and its grommet slide down it as the servo goes in instead of catching on the wall. (The older floor groove towards the shoulder is still there but isn't needed.) |
| Wrist roll | An 11 × 8.6 mm hole (rounded corners) goes from the shaft end of the servo pocket, low down next to the servo's bottom cover, straight out along the servo through the holder's end wall and the forearm (about 29 mm). It comes out on the side of the forearm's wrist end opposite the old 6 mm channel, so the plug pushes straight out. The wrist roll link never comes near it, and the upper arm stays more than 14 mm clear of it over the whole elbow range, fully folded included. (The older floor groove and 6 mm channel are still there but aren't needed.) |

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
| 6803-2RS (17×26×5) | 5 | Roll, wrist-pitch and wrist-yaw idlers, shoulder yaw, wrist roll |
| M3 heat-set inserts (hole Ø4.0) | 41 | incl. 2 in the shoulder-yaw horn plate key and 2 in the upper-arm pocket floor |
| M3×10 socket head | 12 | Cartridge flanges (roll 4, wrist roll 2, wrist pitch 2, wrist yaw 2), shoulder-roll servo ears at the spline end (2, into the holder's inserts) |
| M3×8 socket head + M3 nut | 2 | Shoulder-roll servo ears at the far end, into the nut traps in the pitch link |
| M3×12 socket head | 1 | Wrist-roll flange, the screw next to the long end of the servo: tapped straight into the forearm |
| M2×12 self-tapping | 2 | Wrist pitch and wrist yaw flanges, the screw next to the long end of the servo |
| M2×8 self-tapping | 2 | Micro servo ears → wrist yaw holder (the screws in the servo's bag are fine if they are no longer than 8 mm) |
| M2×5 self-tapping | 6 | Micro servo ears → shoulder yaw, wrist pitch and wrist roll holders, 2 per servo (the blocks are thinner there) |
| M2×8 socket or pan head | 2 | Shoulder yaw horn plate (part A) → horn hub (part B), from the key end face |
| M2 heat-set inserts (M2×3, hole Ø3.2) | 2 | Shoulder yaw horn hub, pressed into the grooved face |
| M3×10 countersunk | 4 | Elbow retaining ring |
| M3×8 socket head | 6 | Roll ear → horn plate (4), shoulder-pitch hub (2) |
| M3×8 countersunk | 3 | Shoulder-roll idler pin flange |
| M3×6 socket head | 12 | Wrist ears → horn plates (8), wrist-roll base → plate (4) |
| M3×30 socket head | 2 | Shoulder-yaw cartridge → upper arm, from the top, through the cartridge lugs |
| M3×16 socket head | 2 | Roll link → shoulder-yaw horn plate, from the yoke floor, down the deep counterbores |
| M2×6 self-tapping | ~24 | Horn arms into the horn pockets (4 per horn) |
| M2×4 self-tapping | 4 | Horn arms into the wrist pitch horn plate (only 3.3 mm under the horn) |
| M2 heat-set inserts (M2×3, hole Ø3.2) | 4 | Shoulder pitch hub |
| M2×6 countersunk | 4 | Shoulder pitch horn clamp → inserts |
| M3 heat-set inserts, short (M3×4, hole Ø4.0) | 4 | Elbow horn hub, in its back face |
| M3×8 socket head | 4 | Elbow disc → horn hub, from the outside of the disc |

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
2. Wrists: put the servo in the cartridge, spline first, with its ears in the slots at each end, and screw both ears to the blocks from the back (M2×5 on the wrist pitch, M2×8 on the wrist yaw). Then slide cartridge + servo into the link from the back face. Shoulder roll: slide the cartridge in, drop the servo in and screw its 4 ears from underneath: M3×10 into the inserts at the spline end (M3×8 also fits), and M3×8 into the 2 nuts at the far end. Slide those 2 nuts into their slots in the pitch link, flat towards the holder, before the cartridge goes in. Either way the case top seats against the front ring. **Wrists: feed the lead into the cable channel at the spline end, round the bearing and out of the exit slot. Shoulder roll: before the servo goes in, push its plug out through the hole at the shaft end of the pocket, and pull the slack out as the servo goes home.**
3. Press the bearing into the cap. Lay the lead in the cap groove, then screw cap + cartridge flange to the link with the long screws (on the wrists, the M2×12 self-tapper goes in the corner next to the long end of the servo).
4. Screw the horn into the horn plate's pocket. Push it onto the spline with the plate flush in the front ring, then fit the centre screw.
5. Slide the yoke over. Screw through the drive ear into the plate inserts.
6. Push the idler pin through the other ear into the bearing.
   - Shoulder roll: 3 countersunk screws.
   - Wrists: press fit, plus a drop of CA glue if it's loose.

**Shoulder yaw: servo dropped into the upper arm, everything screwed from the top**

Parts in `actuators/shoulder_yaw/`: `cartridge`, `hornplate` (part A: key + journal), `horn_hub` (part B), and the upper arm itself (`shoulder_yaw_link`, a print-oriented copy of `links/*_shoulder_yaw_link.stl`). There is no back cap any more: the floor of the upper-arm pocket does that job.

1. Press 2 M3 inserts into the pocket floor in the top of the upper arm, and 2 into the end face of the horn plate's hex key.
2. Trim about 1 mm off each MG92B ear tip. Put the servo in the cartridge, spline towards the ring, sliding its ears up the slots at each end until the case top seats. Screw both ears to the blocks with M2×5 self-tapping screws, from the open end. Leave the lead hanging out of the spline end.
3. Lower the cartridge into the top of the upper arm, ring up, flush with the top face. The ear blocks go down the reliefs at each end of the pocket. Push the plug out through the opening in the side of the arm at the spline end.
4. From the top, fit 2× M3×30 down through the two holes in the ring into the counterbored holes in the cartridge lugs and the floor inserts. Do this before the bearing goes in: the bearing covers part of those holes.
5. Build the horn plate: press the 6803 onto part A's journal from the journal end, glue the cross horn (arms trimmed to 9 mm from the centre) into the grooves on top of the horn hub, flat face up, boss down through the hole in its back. (Before gluing, press 2 M2 inserts into the hub's grooved face, flush, and check the horn still drops into the grooves.) Put part A on top, line up the holes and screw them together with 2 × M2×8 from the key end face, down the deep counterbores. Drop the whole thing into the cartridge ring, horn onto the spline, and press the 6803 into its seat. Fit the servo's centre screw through the key.
6. Offer the upper arm up to the roll link: the hex key goes into the socket in the bottom of the roll link.
7. From inside the yoke, drop 2× M3×16 down the counterbores in the yoke floor and screw them into the key's inserts with a long 2.5 mm hex key.

The arm hangs from the roll link through the horn plate and the 6803. The servo takes only the yaw torque. The cartridge lifts straight out of the upper arm once the bearing assembly is out, and the key pulls straight out of the socket.

**Wrist roll, loaded from the front with a bearing cap**
1. Put the cartridge in the forearm end. Feed the servo's plug into the hole at the shaft end of the pocket and out through the side of the forearm, then push the servo in, bottom first, with its ears in the slots at each end. Screw both ears to the blocks under them from the front (M2×5).
2. Press the 4 M3 inserts into the end of the horn plate's journal. Press the 6803 into the cap from the top (the face against the holder), down onto the lip. Trim the horn arms to 11 mm from the centre and fix the horn in the horn plate's pocket (glue, plus M2×6 in holes within 8 mm of the centre). Push the journal down through the bearing from the top, so the plate's head sits on the inner ring, then offer the cap up so the horn goes onto the spline, and fit the centre screw through the journal.
3. Screw cap + flange down. The screw next to the long end of the servo goes straight into the forearm (no insert): use an M3×12.
4. Offer the wrist roll link up so its boss sits on the bearing's inner ring, and from inside the wrist-roll cup fit 4× M3×6 through the base into the journal's inserts.

**Elbow, horn hub**
1. Put the cartridge in the lobe. Feed the servo's plug into the hole at the spline end of the pocket (the end away from the shoulder) and out through the side of the lobe, then put in the servo, bottom first, with its lead in the slot down the end wall, pulling the slack out through the hole as it goes, then the countersunk retaining ring.
2. Press 4 M3 inserts into the back of the horn hub. Snip the horn arms to 19.8 mm from the centre and glue the horn's arms into the hub's grooves, with its geared hub going down through the open middle of the hub.
3. Push the hub and horn onto the spline, then fit the servo's centre screw into the horn through the open middle from the back of the hub.
4. Fit the forearm over the hub, so the hub sits in the round recess in the elbow disc, and screw it on with 4 × M3×8 from the outside of the disc into the hub's inserts.

**Shoulder pitch**
1. Press 4 M2 inserts into the hub's face. Glue your horn into `shoulder_pitch_hornhub`, screw the horn clamp on over it (4 × M2×6 countersunk) and fit it to the torso servo with the centre screw through the middle.
2. Slide the pitch link's hex socket on and fit 2 radial M3×8 from the top and bottom.

## Things to check before the full print

- **Shoulder-yaw pocket floor.** The upper-arm pocket floor is about 2 mm thick over the elbow cavity (1.75 mm under the wire groove). It only carries the servo, but print the upper arm with solid floors (at least 6 top layers).
- **Shoulder-yaw bearing.** As in the original design, the bearing (now a 6803) is held in the cartridge ring by its press fit, and its inner ring by its press fit on the Ø17 journal. If either is loose, a drop of retaining compound or CA.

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

Then `horn_clamps.py`, on top of that (run it on the release before this change, git commit `7aa2f41`): the M2 insert holes in the shoulder pitch hub and the elbow disc, the recess in the elbow disc, and the two part-B clamps (the shoulder yaw clamp it used to make is gone, see `yaw_6803.py`; the elbow clamp is now the horn hub, see `elbow_horn_hub.py`).

```
git -C ../.. worktree add /tmp/openg1_7aa2f41 7aa2f41
python horn_clamps.py /tmp/openg1_7aa2f41/STL/arms out_clamps
```

It needs numpy, trimesh and manifold3d. Clamp sizes, insert holes and screw radii are at the top of `horn_clamps.py` (`HUB`, `ELB`, `INSERT`). Copy the STLs from `out_clamps/` over `STL/arms/`. The clamps are already in `arm_assembly.scad` (yellow).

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

Then `servo_recess.py` (on the current `STL/arms`): room for a taller micro servo body: a servo-shaped recess in the wrist pitch cap down to the bearing, the wrist roll holder's floor cut out under the servo, and the wrist roll lead hole made taller.

```
python servo_recess.py ../../STL/arms out_servo_recess
```

Sizes are at the top (`PITCH`, `ROLL`). Copy the results from `out_servo_recess/` over `STL/arms/`.

Then `yaw_6803.py` (holder from the current `STL/arms`, horn plate from the release before the horn clamps, git commit `7aa2f41`): the shoulder yaw holder and horn plate rebuilt round a 6803-2RS and a TowerPro MG92B, upper arm and roll link untouched. It also drops the shoulder yaw horn clamp (delete `*_shoulder_yaw_horn_clamp.stl` if you have it).

```
python yaw_6803.py ../../STL/arms /tmp/openg1_7aa2f41/STL/arms out_yaw_6803
```

Bearing, journal, horn cup, screw and MG92B ear-block sizes are at the top of `yaw_6803.py`. Copy the results from `out_yaw_6803/` over `STL/arms/`.

Then `yaw_horn_hub.py` (part A from the current `STL/arms`, once only; horn outline from `7aa2f41`): the horn cup replaced by the horn hub with a back, and the 2 pegs added to part A.

```
python yaw_horn_hub.py ../../STL/arms /tmp/openg1_7aa2f41/STL/arms out_yaw_hub
```

Hub, back, hole and peg sizes are at the top. Copy the results from `out_yaw_hub/` over `STL/arms/` and delete `*_shoulder_yaw_horn_cup.stl`; `arm_assembly.scad` already shows the hub.

Then `roll_ear_depth.py` (on the current `STL/arms`, once only): the shoulder roll's 4 ear screw holes made deeper, in the holder (spline end) and the shoulder pitch link (far end).

```
python roll_ear_depth.py ../../STL/arms out_roll_ear_depth
```

`SPLINE_FLOOR` and `FAR_EXTRA` are at the top. Copy the results from `out_roll_ear_depth/` over `STL/arms/`.

Then `roll_ear_nuts.py` (on the current `STL/arms`, once only): M3 nut traps for the 2 far-end ear screws in the shoulder pitch link, slotted out to the holder pocket, and a 0.2 mm relief in the holder's wall where the nuts sit.

```
python roll_ear_nuts.py ../../STL/arms out_roll_ear_nuts
```

`NUT_AF`, `NUT_H` and `CLEAR_D` are at the top. Copy the results from `out_roll_ear_nuts/` over `STL/arms/`.

Then `yaw_hub_inserts.py` (on the current `STL/arms`, once only): part A's screw holes moved out to 7.0 mm with 6.2 mm deep counterbores for M2×8, and the hub's pilots replaced by Ø3.2 holes for M2 heat-set inserts.

```
python yaw_hub_inserts.py ../../STL/arms out_yaw_inserts
```

`JOIN_R`, `CB_DEPTH` and `INSERT_D` / `INSERT_DEPTH` are at the top. Copy the results from `out_yaw_inserts/` over `STL/arms/`.

Then `wrist_roll_lip.py` (on the current `STL/arms`, once only): a lip under the wrist roll 6805 in the cap (the ledge above it removed, so the bearing goes in from the top), a matching groove in the top of the wrist roll link, and the cap file turned over to print on its flat top face (it rewrites `arm_assembly.scad` to match).

```
python wrist_roll_lip.py ../../STL/arms out_wrist_lip
```

`LIP_ID`, `LIP_T` and `CLEAR` are at the top. Copy the results from `out_wrist_lip/` (including `arm_assembly.scad`) over `STL/arms/`.

Then `yaw_hub_nopegs.py` (on the current `STL/arms`, once only, after `yaw_hub_inserts.py`): the shoulder yaw pegs cut off part A, the hub's peg sockets filled, and part A's counterbores taken to 6.85 mm so the M2×8 goes 2.9 mm into the insert.

```
python yaw_hub_nopegs.py ../../STL/arms out_yaw_nopegs
```

Copy the results from `out_yaw_nopegs/` over `STL/arms/`.

Then `roll_cap_thin.py` (on the current `STL/arms`, once only): the shoulder roll cap 2 mm thinner from its outer face, with the bearing seat moved in to match and the idler pin 2 mm longer.

```
python roll_cap_thin.py ../../STL/arms out_roll_cap
```

`THIN` is at the top. Copy the results from `out_roll_cap/` over `STL/arms/`.

Then `roll_lead_side.py` (on the current `STL/arms`, once only): the shoulder roll lead hole moved from the far end of the servo to the shaft end; the old hole in the pitch link is filled flush with the outside.

```
python roll_lead_side.py ../../STL/arms out_roll_lead
```

The hole size and position are in `NEW` at the top. Copy the results from `out_roll_lead/` over `STL/arms/`.

Then `elbow_lead_channel.py` (on the current `STL/arms`): the 9 × 4.4 mm slot down the elbow pocket's end wall, from the open top to the lead hole, cut in the holder and the upper-arm lobe.

```
python elbow_lead_channel.py ../../STL/arms out_lead_channel
python elbow_lead_channel.py check ../../STL/arms   # servo and a 3.8 mm grommet sliding in; plastic left round the slot
```

The slot size is `SLOT` at the top. Copy the results from `out_lead_channel/` over `STL/arms/`.

Then `wrist_horn_depth.py` (on the current `STL/arms`, once only): the wrist pitch and wrist roll horn pockets taken 2 mm deeper for the MG92B's taller spline.

```
python wrist_horn_depth.py ../../STL/arms out_wrist_horn
```

`DEEPEN` and the wrist roll limit (`r_clip` in `JOINTS`) are at the top. Copy the results from `out_wrist_horn/` over `STL/arms/`.

Then `elbow_horn_hub.py` (on the parts with the elbow clamp, once only): the elbow clamp replaced by a 6 mm horn hub (horn grooves on the servo side, M3 inserts in the back), and the elbow disc's pocket and clamp recess turned into one 6 mm round recess with 4 counterbored M3 holes from the outside.

```
python elbow_horn_hub.py ../../STL/arms out_elbow_hub
```

`GROOVE`, `FLOOR`, `ARM_R`, `SCREW_R`, `INSERT` and the counterbore (`GRIP`) are at the top. Copy the STLs from `out_elbow_hub/` over `STL/arms/` and delete `*_elbow_horn_clamp.stl`. In `arm_assembly.scad` the hub replaces the clamp, 3.84 mm further along its own −z (already done).

Then `wrist_roll_6803.py` (on the current `STL/arms`, once only, after `wrist_roll_lip.py`): the wrist roll rebuilt round a 6803. It makes a Ø26.1 seat and Ø21.2 lip in the cap; a horn plate with a head over the bearing, a Ø17.1 journal and 4 M3 inserts in the journal end (turned over to print on its servo face); and the wrist roll link cut back to a boss on the inner ring, with its M3 holes moved in to match. It rewrites the horn plate's line in `arm_assembly.scad`.

```
python wrist_roll_6803.py ../../STL/arms out_wrist_6803
```

`SEAT_D`, `LIP_D`, `JOURNAL_D`, `LAND_R`, `SCREW_R` and `INSERT_DEPTH` are at the top. Copy the results from `out_wrist_6803/` (including `arm_assembly.scad`) over `STL/arms/`.
