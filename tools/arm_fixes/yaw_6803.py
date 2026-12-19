"""Shoulder yaw rebuilt round a 6803-2RS and a TowerPro MG92B. Holder and horn plate only.

The upper arm (shoulder yaw link) and the roll link are NOT touched. Everything here is in the
shoulder-yaw holder's frame (z = 0 is the top of the upper arm, z runs down into the arm) unless it
says horn-plate frame (the horn plate's own STL frame: key end face at z = 0, the same as the holder
frame shifted by 6.95 mm).

Holder (cartridge):
  * the 6805 seat (Ø37.1 x 7.2) is filled and a 6803 seat cut in its place: Ø26.1, 5 deep from the top,
    on a ledge with a Ø21.2 hole (clears the inner ring and the horn cup);
  * two Ø6.2 holes down through the filled ring to the counterbores of the two M3x30 that hold the
    holder in the arm, so those screws still go in from the top (before the bearing);
  * MG92B: its ears sit about 1.7 mm nearer the shaft than an MG90S's and the shaft is now 1.8 mm
    higher, so the ear blocks are cut back on the ear side from z 18.2 to 14.6 and the ear slots carried
    up to match, the case-top seat goes up 1.8 mm, and the shorter M2 pilot is deepened.
Horn plate, now two parts:
  * part A, `hornplate`: the original hex key (same socket, same M3 inserts, same M3x16 from the roll
    yoke) plus a Ø17 journal 5.25 mm long that the 6803's inner ring presses onto. The two obsolete
    radial nut slots in the key are filled. Two M2 clearance holes, counterbored in the key end face,
    at 30 and 210 deg, 6.5 mm out.
  * part B, `horn_cup`: a Ø20.4 x 2.2 mm ring under the bearing with the micro horn's outline cut right
    through it (the same horn pocket as before, arms cut back to 9 mm from the centre, turned so the
    screws miss them). The horn's arms bear on the end of the journal and the inner ring, and the cup's
    top face carries the inner ring, so the arm hangs off the bearing, not off the servo. Part A and
    part B are screwed together through the key with 2 x M2x12.
  The horn face ends up 1.8 mm nearer the shoulder than before, so an MG92B (2.6 mm taller than an
  MG90S) still clears the arm's pocket floor.

Run from tools/arm_fixes:  python yaw_6803.py <arms_dir> <original_arms_dir> [out_dir]
  arms_dir           current STL/arms (the holder is taken from here)
  original_arms_dir  the arm STLs at git commit 7aa2f41 (the horn plate before the horn clamp)
Needs numpy, trimesh, manifold3d.
"""
import os, sys, numpy as np, trimesh
from manifold3d import Manifold, Mesh, CrossSection, JoinType

PLATE_DZ = 6.95             # holder z = plate z - PLATE_DZ
B6803 = dict(od=26.0, id=17.0, w=5.0)
SEAT_R = 13.05              # 6803 seat (OD + 0.1)
SEAT_DEPTH = 5.0
LEDGE_R = 10.6              # ledge hole: clears the inner ring (Ø~20.2) and the horn cup
JOURNAL_R = 8.5             # Ø17 press fit
LUGS = [(5.4, 13.3), (5.4, -13.3)]   # M3x30 holder screws (holder frame)
LUG_ACCESS_R = 3.1
CUP = dict(r=10.2, t=2.2, arm_clip=9.0, turn=-15.0)      # horn pocket goes right through: the horn's arms
                                                          # bear on the journal end and the inner ring above
JOIN = dict(r=6.5, angles=(30.0, 210.0), clear_r=1.15, cb_r=2.1, cb_depth=2.0, pilot_r=0.8, pilot_depth=2.05)
EARS = dict(new_face=14.6, z_slot=19.0, z_body=16.0, x_boxes=[(-13.5, -6.2), (16.8, 24.0)], y=7.2,
            pilots=[(-8.5, 0.0, 11.9)], seat_raise=(12.0, 15.0))


def to_man(m):
    return Manifold(Mesh(vert_properties=np.asarray(m.vertices, np.float32),
                         tri_verts=np.asarray(m.faces, np.uint32)))


def to_tri(M):
    g = M.to_mesh()
    return trimesh.Trimesh(np.asarray(g.vert_properties)[:, :3], np.asarray(g.tri_verts), process=False)


def cyl(r, z0, z1, x=0.0, y=0.0, seg=160):
    return Manifold.cylinder(z1 - z0, r, r, seg).translate((x, y, z0))


def box(x0, x1, y0, y1, z0, z1):
    return Manifold.cube((x1 - x0, y1 - y0, z1 - z0)).translate((x0, y0, z0))


def pocket_cs(C, z):
    holes = (CrossSection.square((80, 80)).translate((-40, -40)) - C.slice(z)).decompose()
    inner = [h for h in holes if h.bounds()[0] > -39 and h.bounds()[2] < 39]
    return max(inner, key=lambda c: c.area())


def join_pts():
    return [(JOIN['r'] * np.cos(np.radians(a)), JOIN['r'] * np.sin(np.radians(a))) for a in JOIN['angles']]


# ------------------------------------------------------------------ holder
def holder(C):
    top = 0.0
    C = C + cyl(18.6, top, 7.2)                                              # fill the 6805 seat
    C = C - cyl(SEAT_R, -1.0, SEAT_DEPTH)                                     # 6803 seat
    C = C - cyl(LEDGE_R, SEAT_DEPTH - 0.1, 7.35)                              # ledge hole, into the cavity below
    for x, y in LUGS:
        C = C - cyl(LUG_ACCESS_R, -1.0, 7.35, x, y, 48)                       # reach the M3x30 counterbores
    # MG92B: case-top seat 1 mm higher, ear blocks cut back, ear slots carried up
    body = pocket_cs(C, EARS['z_body'])
    z0, z1 = EARS['seat_raise']
    C = C - body.offset(0.05, JoinType.Miter).extrude(z1 - z0).translate((0, 0, z0))
    boxes = CrossSection()
    for xa, xb in EARS['x_boxes']:
        boxes = boxes + CrossSection.square((xb - xa, 2 * EARS['y'])).translate((xa, -EARS['y']))
    slot = (boxes - C.slice(EARS['z_slot'])) - body.offset(-0.15, JoinType.Miter)
    C = C - slot.extrude(EARS['z_slot'] - EARS['new_face']).translate((0, 0, EARS['new_face']))
    for x, y, zt in EARS['pilots']:
        C = C - cyl(0.8, zt, EARS['new_face'] + 0.1, x, y, 32)
    return C


# ------------------------------------------------------------------ horn plate, part A and part B (plate frame)
def part_a(P):
    key = P ^ box(-30, 30, -30, 30, -1.0, 6.7)
    # fill the two old radial nut slots in the key (left from the old yaw-link socket, unused)
    hullk = key.hull()
    traps = box(4.8, 9.7, -2.2, 2.2, 0.95, 5.55) + box(-9.7, -4.8, -2.2, 2.2, 0.95, 5.55)
    key = key + (traps ^ hullk)
    j0, j1 = 6.6, PLATE_DZ + SEAT_DEPTH
    A = key + cyl(JOURNAL_R, j0, j1)
    A = A - cyl(2.5, -1.0, j1 + 1.0, seg=48)                                   # centre screw access
    for x, y in join_pts():
        A = A - cyl(JOIN['clear_r'], -1.0, j1 + 1.0, x, y, 32)
        A = A - cyl(JOIN['cb_r'], -1.0, JOIN['cb_depth'], x, y, 32)
    return A, j1


def part_b(P, j1):
    z0, z1 = j1, j1 + CUP['t']
    B = cyl(CUP['r'], z0, z1) - cyl(2.5, z0 - 1, z1 + 1, seg=48)
    # the original horn pocket (2.2 deep, from the old face at plate z 15.95), arms cut back, turned
    disc = CrossSection.circle(CUP['arm_clip'], 96)
    cs = (disc - P.slice(14.85)).rotate(CUP['turn'])                           # pocket outline, mid-depth
    B = B - cs.extrude(CUP['t'] + 2.0).translate((0, 0, z0 - 1.0))
    for x, y in join_pts():
        B = B - cyl(JOIN['pilot_r'], z0 - 1.0, z0 + JOIN['pilot_depth'], x, y, 32)
    return B, z0


def main():
    if len(sys.argv) < 3:
        sys.exit(__doc__)
    src, orig = sys.argv[1], sys.argv[2]
    out = sys.argv[3] if len(sys.argv) > 3 else os.path.join(os.path.dirname(os.path.abspath(__file__)), 'out_yaw_6803')
    for side in ('left', 'right'):
        d = f'{side}/actuators/shoulder_yaw'
        C = to_man(trimesh.load(os.path.join(src, d, f'{side}_shoulder_yaw_cartridge.stl')))
        P = to_man(trimesh.load(os.path.join(orig, d, f'{side}_shoulder_yaw_hornplate.stl')))
        H = holder(C)
        A, j1 = part_a(P)
        B, bz = part_b(P, j1)
        os.makedirs(os.path.join(out, d), exist_ok=True)
        for name, M, shift in (('cartridge', H, 0.0), ('hornplate', A, 0.0), ('horn_cup', B, -bz)):
            t = to_tri(M); t.apply_translation((0, 0, shift))
            t = trimesh.Trimesh(t.vertices, t.faces, process=True)               # weld, as a slicer would
            if t.body_count > 1:                                               # drop zero-volume slivers
                parts = sorted(t.split(only_watertight=False), key=lambda b: -abs(b.volume))
                if all(abs(b.volume) < 0.01 for b in parts[1:]):
                    t = parts[0]
            ok = t.is_watertight and t.body_count == 1
            t.export(os.path.join(out, d, f'{side}_shoulder_yaw_{name}.stl'))
            print(f'{d}/{side}_shoulder_yaw_{name}.stl: {"ok" if ok else "CHECK"}  {t.volume / 1000:.2f} cm3')
        print(f'   horn cup sits at plate z {bz:.2f} (holder z {bz - PLATE_DZ:.2f}); horn face at holder z '
              f'{bz + CUP["t"] - PLATE_DZ:.2f}')


if __name__ == '__main__':
    main()
