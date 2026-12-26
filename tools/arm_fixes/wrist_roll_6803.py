"""Wrist roll rebuilt round a 6803-2RS (17 x 26 x 5), the bearing the other joints use, instead of the 6805.

Sizes are in the horn plate's own frame: z is the joint axis, z 0 the old plate's wrist-side face, the servo side up.
The servo, its holder and the horn pocket don't move.

  cap         new 6803 seat, Ø SEAT_D from BRG_LO to BRG_HI, on a lip with a Ø LIP_D hole (clears the turning
              inner ring, carries the outer ring). The bearing goes in from the top (the holder side), as before.
  horn plate  head above the bearing, same horn pocket, cut down to r HEAD_R; it sits on the inner ring
              (r <= LAND_R) and is HEAD_GAP clear of the outer ring beyond that. Below it a Ø JOURNAL_D journal goes
              through the bearing and stops 0.1 mm short of its far face. The old M3 insert holes are filled;
              4 new ones (Ø4.0, INSERT_DEPTH deep) go into the journal end, at r SCREW_R between the horn arms.
              The file is turned over to print on its servo face (the journal would otherwise hang the head in air).
  wrist link  its face is cut back so a boss (r < LAND_R) presses on the inner ring's far face, and an annular
              groove clears the new lip by CLEAR. The old M3 holes are filled and new ones cut at r SCREW_R,
              Ø3.4 through UNDER_HEAD of link, Ø HEAD_CB counterbores from the cup. Use M3x6.
              Both copies of the link are changed (links/ and actuators/wrist_roll/).

The link's screws clamp the inner ring between the link's boss and the plate's head, so the plate, bearing and
link are one unit. The hand's weight goes link -> screws -> plate head -> inner ring -> 6803 -> lip -> cap,
and side loads go into the bearing; the servo only turns it.

Run from tools/arm_fixes:  python wrist_roll_6803.py <arms_dir> [out_dir]   (once only, on the parts after
wrist_roll_lip.py). Needs numpy, trimesh, manifold3d. Writes the parts and an updated arm_assembly.scad.
"""
import os, re, sys, numpy as np, trimesh
from yaw_6803 import to_man, to_tri, cyl
from elbow_cable import world
from wrist_roll_lip import kabsch, FLIP

BRG_LO, BRG_HI = -1.5, 3.5    # 6803, 5 wide; its top stays 1.3 mm under the horn pocket floor (z 4.8)
SEAT_D = 26.1                 # 6803 OD 26 + 0.1, as on the shoulder yaw
LIP_D, LIP_T = 21.2, 1.6      # as the shoulder yaw ledge: clears the inner ring, carries the outer ring
SEAT_WALL_R = 18.6            # fills the old Ø37.1 seat out to its wall
LIP_OR = 16.5                 # new lip joins the old lip (r 16.3 .. 20.2)
JOURNAL_D = 17.1              # 6803 bore 17; a push fit
LAND_R = 9.9                  # inner ring land
HEAD_R = 12.6
HEAD_GAP = 0.3
SCREW_R, SCREW_ANG = 5.5, (45, 135, 225, 315)   # between the horn arms
INSERT_D, INSERT_DEPTH = 4.0, 4.4
OLD_SCREW_R = 8.8
CLEAR = 0.4
UNDER_HEAD = 3.0
HEAD_CB = 6.0
CENTRE_D = 5.0


def ring(r0, r1, z0, z1, seg=192):
    return cyl(r1, z0, z1, 0, 0, seg) - cyl(r0, z0 - 1, z1 + 1, 0, 0, seg)


def pts(r, angs):
    return [(r * np.cos(np.radians(a)), r * np.sin(np.radians(a))) for a in angs]


def old_inserts(mesh):
    out = []
    for e in mesh.section(plane_origin=[0, 0, 2.0], plane_normal=[0, 0, 1]).discrete:
        x, y = e[:, 0], e[:, 1]
        cx, cy, c = np.linalg.lstsq(np.c_[2 * x, 2 * y, np.ones(len(x))], x * x + y * y, rcond=None)[0]
        r = np.sqrt(c + cx * cx + cy * cy)
        if 1.8 < r < 2.2 and np.hypot(cx, cy) > 6:
            out.append((cx, cy))
    assert len(out) == 4, out
    return out


def fix_cap(C0):
    return C0 + ring(SEAT_D / 2, SEAT_WALL_R, BRG_LO, BRG_HI) + ring(LIP_D / 2, LIP_OR, BRG_LO - LIP_T, BRG_LO + 0.01)


def fix_plate(P0, olds, top):
    F = P0
    for x, y in olds:                                   # fill the old insert holes
        F = F + cyl(INSERT_D / 2 + 0.05, -0.01, 4.6, x, y, 48)
    head = (F ^ cyl(HEAD_R, BRG_HI + HEAD_GAP, top + 1)) + (F ^ cyl(LAND_R, BRG_HI - 0.01, BRG_HI + HEAD_GAP + 0.01))
    journal = cyl(JOURNAL_D / 2, BRG_LO + 0.1, BRG_HI + 0.02)
    P = head + journal - cyl(CENTRE_D / 2, BRG_LO - 1, BRG_HI + 1, 0, 0, 48)
    for x, y in pts(SCREW_R, SCREW_ANG):
        P = P - cyl(INSERT_D / 2, BRG_LO, BRG_LO + 0.1 + INSERT_DEPTH, x, y, 48)
    return P


def fix_link(L0, olds):
    L = L0
    for x, y in olds:                                   # fill the old holes and counterbores up to the cup floor
        L = L + cyl(3.6, -7.45, 0, x, y, 48)
    L = L - cyl(LAND_R, BRG_LO, 2) - ring(LAND_R, 16.9, BRG_LO - LIP_T - CLEAR, 2)
    for x, y in pts(SCREW_R, SCREW_ANG):
        L = L - cyl(1.7, -15, 2, x, y, 40) - cyl(HEAD_CB / 2, -15, BRG_LO - UNDER_HEAD, x, y, 48)
    return L


def mat(M):
    return '[' + ','.join('[' + ','.join(f'{v:.6f}' for v in row) + ']' for row in M) + ']'


def main():
    if len(sys.argv) < 2:
        sys.exit(__doc__)
    src = sys.argv[1]
    out = sys.argv[2] if len(sys.argv) > 2 else os.path.join(os.path.dirname(os.path.abspath(__file__)), 'out_wrist_6803')
    os.makedirs(out, exist_ok=True)
    scad = open(os.path.join(src, 'arm_assembly.scad')).read()
    for side in ('left', 'right'):
        W = world(src, side); sys.modules.pop('asm', None)
        Pi = np.linalg.inv(W[f'{side}_wrist_roll_hornplate'])
        d = f'{side}/actuators/wrist_roll'
        outs = []
        # cap, in the plate frame
        cf = os.path.join(d, f'{side}_wrist_roll_cap.stl'); Tc = Pi @ W[f'{side}_wrist_roll_cap']
        ct = trimesh.load(os.path.join(src, cf)); ct.apply_transform(Tc)
        C0 = to_man(ct); C = fix_cap(C0)
        outs.append((cf, C.transform(np.linalg.inv(Tc)[:3, :]), C0))
        # horn plate (its file is in the plate frame); turned over to print on its servo face
        pf = os.path.join(d, f'{side}_wrist_roll_hornplate.stl')
        pt = trimesh.load(os.path.join(src, pf)); top = pt.bounds[1, 2]
        olds = old_inserts(pt)
        P0 = to_man(pt); P = fix_plate(P0, olds, top)
        Fp = FLIP.copy(); Fp[2, 3] = top
        outs.append((pf, P.transform(Fp[:3, :]), P0))
        m = re.search(r'multmatrix\((\[\[.*?\]\])\) import\("' + re.escape(pf.replace(os.sep, '/')), scad)
        scad = scad[:m.start(1)] + mat(np.array(eval(m.group(1))) @ np.linalg.inv(Fp)) + scad[m.end(1):]
        # wrist roll link, both copies
        lk = f'{side}/links/{side}_wrist_roll_link.stl'; Tl = Pi @ W[f'{side}_wrist_roll_link']
        lt = trimesh.load(os.path.join(src, lk)); lt.apply_transform(Tl)
        L0 = to_man(lt); L = fix_link(L0, olds)
        outs.append((lk, L.transform(np.linalg.inv(Tl)[:3, :]), L0))
        cp = os.path.join(d, f'{side}_wrist_roll_link.stl')
        a = trimesh.load(os.path.join(src, lk)); b = trimesh.load(os.path.join(src, cp))
        K = kabsch(a.vertices, b.vertices); assert np.abs(trimesh.transform_points(a.vertices, K) - b.vertices).max() < 1e-3
        outs.append((cp, outs[-1][1].transform(K[:3, :]), L0))
        print(f'{side}: cap +{(C - C0).volume():.0f} mm3, plate {P0.volume():.0f} -> {P.volume():.0f} mm3, '
              f'link {L0.volume():.0f} -> {L.volume():.0f} mm3')
        for rel, M, _ in outs:
            t = to_tri(M); t = trimesh.Trimesh(t.vertices, t.faces, process=True)
            if t.body_count > 1:                         # drop zero-volume slivers left on coincident faces
                t = max(t.split(only_watertight=False), key=lambda b: abs(b.volume))
            os.makedirs(os.path.dirname(os.path.join(out, rel)), exist_ok=True); t.export(os.path.join(out, rel))
            print(f'  {rel}: {"ok" if t.is_watertight and t.body_count == 1 else "CHECK"}  {t.volume / 1000:.2f} cm3')
    open(os.path.join(out, 'arm_assembly.scad'), 'w').write(scad)


if __name__ == '__main__':
    main()
