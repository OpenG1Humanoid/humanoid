# arm_fixes

These scripts recut the arm horn pockets and the servo cable channels, and reinforce the shoulder roll link. They work straight on the arm STLs, because the original arm generator isn't in this repo.

Each part goes through the same steps:
1. Voxelise it into a signed-distance grid, 0.08–0.15 mm per voxel (`geom.cpp`).
2. Fill the old pocket and cut the new shapes.
3. Run marching cubes, then QEM decimation back to a normal triangle count.
4. Check that the result is watertight and a single shell.

Away from the edits, the surface moves by less than about 0.15 mm.

- `jobs.py`: what gets cut where. `HORN` and `WIRE` at the top hold the sizes.
- `meshedit.py`: the SDF grid, primitives (box, cylinder, polygon, horn shape) and mesh checks.
- `reinforce.py`: thickens the inside of the shoulder roll link's cup, keeping clear of the pitch side swept over the roll range. Run it after `jobs.py`.
- `reinforce2.py wrist_roll wrist_yaw`: the same inside thickening for the wrist yokes.
- `newyaw.py horn|cart|yaw|roll <side>`: the shoulder yaw moved into the upper arm. Upper arm: old socket filled, cartridge pocket, floor inserts, wire groove, plug channel. Cartridge: full-height lugs with M3 through-holes. Horn plate: 2 inserts in the key. Roll link (from the original): empty ring and old pocket filled solid, hex socket, 2 M3 holes from the yoke floor. Uses `lugfix.py` (2D outlines), `thicken.py` (smooth inward wall thickening) and the pitch-side sweep from `sweep2.py` (`sw2_<side>_*.npz`).
- `horn_clamps.py <pre-change STL/arms>`: part-B horn clamps for the shoulder pitch hub, shoulder yaw plate and elbow disc, and the M2 insert holes (plus the elbow recess) in part A. Exact mesh booleans (manifold3d).
- `ear_reach.py <pre-change STL/arms>`: wrist pitch and wrist roll holders, screw blocks trimmed 3.2 mm on the ear side for servos whose ears sit nearer the case top; `ear_reach.py check <arms>` tests a servo ear over the new range against holder and link.
- `elbow_cable.py <STL/arms> [elbow] [wrist_roll]`: 11 × 6 mm plug-sized lead holes: from the spline end of the elbow servo pocket straight out of the upper-arm lobe, and from the shaft end of the wrist roll servo pocket straight out of the side of the forearm (holder and link each time); `elbow_cable.py check` tests them against the next link over its range.
- `yaw_cable_side.py <STL/arms>`: shoulder yaw lead opening in the upper arm moved to the servo's spline end; the old far-end opening filled flush (outside rebuilt from the hull of the wall round it). Run once.
- `roll_screws.py <STL/arms>`: the roll link's two screw counterbores (yoke floor → yaw key) taken deeper at the same Ø6.6, so M3×16 replaces M3×50.
- `servo_recess.py <STL/arms>`: room for a taller micro servo body: servo-shaped recess in the wrist pitch cap (down to the 6803), wrist roll holder floor cut out under the servo, wrist roll lead hole 2.6 mm taller.
- `yaw_6803.py <STL/arms> <7aa2f41 STL/arms>`: shoulder yaw holder and horn plate rebuilt round a 6803-2RS and an MG92B (horn plate in two parts: key + Ø17 journal, and a horn cup under the bearing); upper arm and roll link untouched.
- `yaw_horn_hub.py <STL/arms> <7aa2f41 arms>`: shoulder yaw horn cup replaced by a horn hub with a 1.5 mm back under the horn's arms, plus 2 pegs on part A's journal into the hub (run once).
- `roll_ear_depth.py <STL/arms>`: shoulder roll servo ear screw holes deeper (holder insert holes +1.85 mm at Ø3.3, pitch link pilots +3 mm), so the screws go fully home (run once).
- `roll_ear_nuts.py <STL/arms>`: M3 nut traps for the shoulder roll's 2 far-end ear screws in the shoulder pitch link (slot out to the holder pocket) and a 0.2 mm relief in the holder wall (run once).
- `roll_lead_side.py <STL/arms>`: shoulder roll lead hole moved from the far end of the servo to the shaft end; the old hole in the shoulder pitch link filled flush (run once).
- `yaw_hub_inserts.py <STL/arms>`: shoulder yaw part A / horn hub joined with M2×8 into M2 heat-set inserts in the hub (deeper counterbores in A, Ø3.2 insert holes in the hub; run once).
- `roll_cap_thin.py <STL/arms>`: shoulder roll cap 2 mm thinner from its outer face, bearing seat moved in to match, idler pin 2 mm longer (run once).
- `wrist_roll_lip.py <STL/arms>`: lip under the wrist roll 6805 so the wrist can't pull it out, matching groove in the wrist roll link, cap turned over for printing, `arm_assembly.scad` updated (run once).
- `wrist_roll_6803.py <STL/arms>`: wrist roll rebuilt round a 6803 instead of the 6805: new seat and lip in the cap, horn plate with a head over the bearing and a Ø17.1 journal with 4 M3 inserts (printed servo face down), wrist roll link cut back to a boss on the inner ring with its M3 holes moved in; `arm_assembly.scad` updated (run once, after `wrist_roll_lip.py`).
- `yaw_hub_nopegs.py <STL/arms>`: shoulder yaw pegs removed from part A, hub peg sockets filled, part A counterbores 6.85 mm deep so the M2×8 goes 2.9 mm into the insert (run once, after `yaw_hub_inserts.py`).
- `elbow_lead_channel.py <STL/arms>`: a 9 × 4.4 mm slot down the elbow pocket's end wall (holder and upper-arm lobe) so the servo lead and grommet slide down to the lead hole.
- `wrist_horn_depth.py <STL/arms>`: wrist pitch and wrist roll horn pockets 2 mm deeper for the MG92B's taller spline; the plates' outsides are unchanged (run once).
- `elbow_horn_hub.py <STL/arms>`: elbow clamp replaced by a horn hub (horn arm grooves on top, open Ø18.4 middle for the horn's gear, M3 inserts in the back) that the elbow disc screws onto from outside; horn 2.16 mm nearer the servo (run once).
- `check3.py <side>` / `asm3.py`: the new parts assembled; overlaps at several yaw angles, insertion paths, elbow parts.
- `joints.py`, `asm.py`: read `arm_assembly.scad` to get each servo cartridge's spline axis and its cap/link transforms.

The run steps are in `STL/arms/README.md` under "Changing the horn pockets or cable channels". Always run the scripts on the original (pre-fix) STLs. They fill the old pocket based on its measured size.
