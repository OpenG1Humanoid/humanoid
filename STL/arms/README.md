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

**The micro servos keep their mounting ears.** Each micro holder (shoulder yaw, wrist roll, wrist pitch, wrist yaw) has a slot at both ends of the servo pocket for the ears. The slot runs from the end the servo goes in to just past the ears, so the servo slides in with its ears on, and its case top still seats on the same face as before, so the spline hasn't moved. Where the ears reach past the holder wall, the link that holds it has a matching relief about 3 mm deep. The ears aren't screwed down: the holder still clamps the body, and the ears sitting in their slots stop the servo shifting or twisting.

The slots take a normal 23×12 micro servo ear (MG90S, MG92B, SG90): up to 33 mm tip to tip, with the tab's top face about 4.3 mm below the case top. Check yours on `fit_tests/micro_servo_ear_test.stl` first. The standard servos keep their ears too (the DS32xx ears are aluminium).

Two flange screws sat right where an ear has to pass, so they changed (same holes in the cap and the cartridge flange):
- **Wrist pitch and wrist yaw:** the screw at the corner next to the long end of the servo is now an **M2×12 self-tapping** screw into a 1.6 mm pilot hole in the link (no insert). It goes through the old M3 clearance holes.
- **Wrist roll:** the screw next to the long end of the servo is now an **M3×12 screw tapped straight into the forearm** (2.5 mm pilot hole, no insert).

![Micro servo ear slots](../../Assets/micro_servo_ear_slots.png)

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
| Standard | Ø14.0 | 9.2 → 7.2 mm | 3.0 mm (elbow disc: 5.2) | shoulder roll plate, shoulder pitch hub, elbow disc |
| Micro | Ø8.0 | 6.0 → 4.6 mm | 2.2 mm | shoulder yaw, wrist roll, wrist pitch, wrist yaw plates |

- The pocket has a **round hub**, because real horns have a round hub that is wider than the arms.
- On the horn plates and the shoulder pitch hub, the **arm slots run out through the rim**. Horn arms of any length drop in, so cross horns with two long and two short arms fit too.
- The elbow disc's face is visible, so its arms stop at a radius of 21 mm. Snip anything longer.
- On the wrist pitch and wrist yaw plates, the horn sits inside the cartridge's front ring. **Snip arm tips longer than 12.5 mm from the centre.**
- Fix each horn with 4 × M2×6 self-tapping screws through its arm holes into the plate.
- **Print `fit_tests/horn_pocket_test_std.stl` and `horn_pocket_test_micro.stl` first.** If a horn is tight or very loose, change `HORN` in `tools/arm_fixes/jobs.py` and re-run it (see below).

## Cables

A servo's lead comes out of the **spline end** of the case, low down next to the bottom cover. Each cartridge has a channel from there to the cable exit slot at the far end. From the exit slot, a 6 mm channel in the link runs toward the torso:
- roll → torso opening
- yaw → out of the side of the upper arm near the top, through an 11.5 × 6.5 mm channel the servo plug fits through, then up the outside to the roll yoke
- elbow → back of the upper arm
- wrist roll → top of the forearm
- wrist pitch and yaw → inside the wrist cup and under the neck

| Joint | Cable path inside the cartridge |
|---|---|
| Shoulder roll | The lead drops into the ear slot at the spline end. It runs round the 6803 bearing in a 6 × 3 mm channel in the bottom of the cartridge, then along a 2 mm groove in the cap to the exit slot. |
| Wrist pitch, wrist yaw | The lead goes into a short tunnel in the spline-end wall, which has a 0.6 mm floor over the bearing bore. It runs round the 6803 in a 4.2 × 3 mm channel, then along a 1.6 mm groove in the cap to the exit slot. |
| Shoulder yaw | There is a notch through the spline-end wall at the bottom of the servo. The lead runs along a 1.6 mm groove in the floor of the upper-arm pocket, under the servo, to an **11.5 × 6.5 mm channel** out through the side of the upper arm. The channel is big enough to pass a standard 3-pin servo plug, so the plug doesn't have to be cut off. |
| Elbow, wrist roll | There is a notch through the spline-end wall at the bottom of the servo. The lead runs along a 1.5 mm groove in the cartridge floor to the exit slot. The floor is 1 mm thick under the groove. |

On the yoke joints, the bottom of the servo sits right over the idler bearing's bore, which turns with the yoke. The channel goes round the bearing so the wire never lies on anything that moves.

Across each joint, the wires run outside with a service loop, as on most hobby-servo arms. Fit plugs after routing.

## Shoulder roll link: solid cup

In the stock G1, the roll link's ears hang off the base through a thin outer skin, with an **empty ring** between that skin and the yaw cylinder, just under the yoke floor. In plastic that is the weak point. The roll link here is your **original** roll link with:

- the empty ring filled **solid**, inside the existing skin, up to the yoke floor. At the front, where the skin is open for the pitch side to swing through, the fill stops 2 mm clear of it over the full roll range. Every new surface is either the original skin, the original yoke floor or that clearance surface, so there are no blobs;
- the side walls between the yoke floor and the ears **thickened inward by up to 4 mm** (about 21 cm³). The new inner face is a constant 4 mm offset of the original wall, or, where the pitch link passes closer, a surface 2 mm clear of it over the full roll range (−95…133°, worked out from the actual pitch link and roll cartridge). The yoke floor stays flat; ~1 mm seams in the skin are closed first;
- the old shoulder-yaw cartridge pocket, its screw holes and the old 6 mm cable hole filled solid (the servo has moved to the upper arm);
- a hex socket in the bottom for the yaw horn plate's key, with a 0.3 mm recess over the plate's shoulder;
- two M3 holes from the yoke floor straight down to the socket, counterbored at the floor, for the M3×50 that hold the horn plate.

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
| M3 heat-set inserts (hole Ø4.0) | 39 | incl. 2 in the shoulder-yaw horn plate key and 2 in the upper-arm pocket floor |
| M3×10 socket head | 10 | Cartridge flanges (roll 4, wrist roll 2, wrist pitch 2, wrist yaw 2) |
| M3×12 socket head | 1 | Wrist-roll flange, the screw next to the long end of the servo: tapped straight into the forearm |
| M2×12 self-tapping | 2 | Wrist pitch and wrist yaw flanges, the screw next to the long end of the servo |
| M3×10 countersunk | 4 | Elbow retaining ring |
| M3×8 socket head | 6 | Roll ear → horn plate (4), shoulder-pitch hub (2) |
| M3×8 countersunk | 3 | Shoulder-roll idler pin flange |
| M3×6 socket head | 12 | Wrist ears → horn plates (8), wrist-roll base → plate (4) |
| M3×30 socket head | 2 | Shoulder-yaw cartridge → upper arm, from the top, through the cartridge lugs |
| M3×50 socket head | 2 | Roll link → shoulder-yaw horn plate, from the yoke floor |
| M2×6 self-tapping | ~28 | Horn arms into the horn pockets (4 per horn) |

## Printing

- The 0.4 mm nozzle is fine. Use at least 4 walls; everything was designed with 1.6 mm walls.
- Print the fit tests in `fit_tests/` first: the two horn pocket tests and `micro_servo_ear_test.stl` (drop a micro servo in from the open side with its ears on: the case top should touch the plate and the ears should sit free in the slots).
- Bearing seats are bore = OD + 0.10 mm (a light press fit). The M3 insert holes are Ø4.0.
- Cartridges slide into their pockets with 0.25 mm clearance per side.
- The cable channels in the cartridges print as short bridges over the flange, so no supports are needed.

## How each joint goes together

**Yoke joints (shoulder roll, wrist pitch, wrist yaw), loaded from the back**
1. Press heat inserts into the link's flange face, the horn plate (4) and, for shoulder roll only, the idler ear (3). On the wrists, the small hole next to the long end of the servo pocket gets no insert: it is the pilot for the M2 screw.
2. Slide the cartridge into the host link from the back face and drop the servo in, spline first, with its ears in the slots at each end. Its case top seats against the front ring. **Feed the lead into the cable channel at the spline end, round the bearing and out of the exit slot.**
3. Press the bearing into the cap. Lay the lead in the cap groove, then screw cap + cartridge flange to the link with the long screws (on the wrists, the M2×12 self-tapper goes in the corner next to the long end of the servo).
4. Screw the horn into the horn plate's pocket. Push it onto the spline with the plate flush in the front ring, then fit the centre screw.
5. Slide the yoke over. Screw through the drive ear into the plate inserts.
6. Push the idler pin through the other ear into the bearing.
   - Shoulder roll: 3 countersunk screws.
   - Wrists: press fit, plus a drop of CA glue if it's loose.

**Shoulder yaw: servo dropped into the upper arm, everything screwed from the top**

Parts in `actuators/shoulder_yaw/`: `cartridge`, `hornplate`, and the upper arm itself (`shoulder_yaw_link`, a print-oriented copy of `links/*_shoulder_yaw_link.stl`). There is no back cap any more: the floor of the upper-arm pocket does that job.

1. Press 2 M3 inserts into the pocket floor in the top of the upper arm, and 2 into the end face of the horn plate's hex key.
2. Put the servo in the cartridge, spline towards the big ring, sliding its ears down the slots at each end. Fold the lead out through the notch at the spline end.
3. Lower the cartridge into the top of the upper arm, ring up, flush with the top face. The ears go down the reliefs at each end of the pocket. Lay the lead in the floor groove and push the plug out through the channel in the side of the arm.
4. From the top, fit 2× M3×30 down through the counterbored holes in the cartridge lugs (they sit just under the bearing seat) into the floor inserts.
5. Press the 6805 into the cartridge's top ring. Screw the cross horn into the horn plate, push the plate through the bearing onto the spline and fit the centre screw through the key.
6. Offer the upper arm up to the roll link: the hex key goes into the socket in the bottom of the roll link.
7. From inside the yoke, fit 2× M3×50 down through the yoke floor into the key's inserts.

The arm hangs from the roll link through the horn plate and the 6805. The servo takes only the yaw torque. Checked on the assembled parts at yaw 0, ±60 and ±150: nothing touches. The cartridge lifts straight out of the upper arm and the key pulls straight out of the socket.

**Wrist roll, loaded from the front with a bearing cap**
1. Put the cartridge in the forearm end. Lay the servo lead in the floor groove and out of the exit slot, then push the servo in, bottom first, with its ears in the slots at each end.
2. Put the 6805 in the cap, then fit the horn plate and centre screw.
3. Screw cap + flange down. The screw next to the long end of the servo goes straight into the forearm (no insert): use an M3×12.
4. From inside the wrist-roll cup, fit 4× M3×6 through the base into the plate.

**Elbow, horn direct**
1. Put the cartridge in the lobe. Lay the servo lead in the floor groove and out of the exit slot, then put in the servo, then the countersunk retaining ring.
2. Screw the horn into the pocket on the inside of the elbow disc.
3. Push the forearm onto the spline. Fit the centre screw through the small hole in the disc's outer face.

**Shoulder pitch**
1. Screw your horn into `shoulder_pitch_hornhub` and fit it to the torso servo.
2. Slide the pitch link's hex socket on and fit 2 radial M3×8 from the top and bottom.

## Things to check before the full print

- **Shoulder-yaw pocket floor.** The upper-arm pocket floor is about 2 mm thick over the elbow cavity (1.75 mm under the wire groove). It only carries the servo, but print the upper arm with solid floors (at least 6 top layers).
- **Shoulder-yaw bearing.** As in the original design, the 6805 is held in the cartridge ring by its press fit. If yours is loose, a drop of retaining compound or CA on the outer ring.

- **Shoulder pitch hub.** The hub assumes the torso servo's horn sits about 2 mm inboard of the pitch link face (y ≈ −2 in the G1 frame). That is a best reading of the shoulder-block pocket, so check it against your torso.
- **Elbow and shoulder pitch have no extra support bearing.** They are single-sided (cantilever) joints. The servo's own ball bearings carry the side load, which is small.
- **Servo lead exits.** The channels are sized for a flat 3-wire lead about 4.5 × 1.4 mm (standard) or 3.6 × 1.1 mm (micro). A servo with a large rubber grommet where the lead leaves the case may need the grommet trimmed.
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
python ear_slots.py          # 4 micro cartridges + 3 links per side, and fit_tests/micro_servo_ear_test.stl
python ear_slots.py check    # servo with ears (32.2/32.5/33 mm) at home and sliding in; walls round every new cut
```

It needs numpy, trimesh and manifold3d. The slot sizes (`EAR_OUT`, `EAR_TOP`, `EAR_BOT`) and the servo model (`SERVO`) are at the top of `ear_slots.py`. Copy the results from `out_ears/` over `STL/arms/`.
