"""Wrist roll: horn plate snug in the 6805, with a full flange and a screw-on cap that clamps the inner ring.

The horn plate was a Ø24.95 journal (loose in the 6805's Ø25 bore) with four small tabs between the horn arms
as its only shoulder, and nothing on the wrist side of the bearing, so the plate could rattle and work out.

All sizes are in the horn plate's own frame: z is the joint axis, z 0 its old wrist-side face, the servo side up.
The 6805 sits on the cap's lip from z BRG_LO (0.23) to BRG_HI (7.23).

  horn plate   journal Ø JOURNAL_D (a push fit), from Z_END to BRG_HI. Its wrist face is cut back to Z_END,
               0.1 mm short of the bearing, so the cap ring presses on the inner ring, not on the plate.
               Full flange out to r FLANGE_R from BRG_HI to the top, so the inner ring is carried all round.
               The horn slots are closed beyond r 11.05 (the horn arms were already trimmed to 11 mm).
               4 x Ø1.6 pilots (PILOT_DEPTH) for the cap screws, under the horn arms, clear of the M3 inserts.
  cap ring     new part `*_wrist_roll_hornplate_cap.stl`: Ø CAP_D x CAP_T, under the bearing, pressing on the
               inner ring (stepped back 0.3 mm beyond r 14.3 so it can't rub the seals or outer ring).
               Holes: Ø5.2 centre (servo's centre screw), 4 x Ø3.4 for the wrist link's M3 screws,
               4 x Ø2.3 for its own M2x5 screws into the plate. It sits inside the cap's lip, 0.8 mm clear.
  wrist link   its raised face (r < 15.9, which sat 0.23 under the bearing) is cut back to the groove floor,
               so the cap ring fits between the bearing and the link; Ø4.4 x 1.8 recesses for the M2 heads.
               The M3 counterbores are 1.4 mm shallower, so 2.6 mm of link stays under each head:
               use M3x8 (was M3x6). Both copies of the link are changed (links/ and actuators/wrist_roll/).

Load path for the hand's weight: wrist link -> cap ring -> inner ring -> 6805 -> lip -> cap. The plate's flange
clamps the inner ring from the other side, so the plate, bearing and cap ring are one unit.

Run from tools/arm_fixes:  python wrist_roll_cap.py <arms_dir> [out_dir]   (once only, after wrist_roll_lip.py)
Needs numpy, trimesh, manifold3d. Writes the parts and an updated arm_assembly.scad to out_dir.
"""
import os, re, sys, numpy as np, trimesh
from yaw_6803 import to_man, to_tri, cyl
from elbow_cable import world
from wrist_roll_lip import kabsch

JOURNAL_D = 25.15     # 6805 bore 25.0; the old Ø24.95 printed loose. Sand it if your printer runs large.
BRG_LO, BRG_HI = 0.228, 7.228   # 6805 (7 wide) on the cap's lip
Z_END = BRG_LO + 0.1  # plate's wrist face, just short of the bearing
FLANGE_R = 14.3       # inner ring's land is r 12.5 to ~14.3
SLOT_R = 11.05        # horn slots closed beyond this
CAP_D, CAP_T = 31.0, 2.0
CAP_RELIEF_R = 14.3
LINK_FACE = BRG_LO - CAP_T    # -1.772, the link's groove floor
LINK_BOSS_R = 16.0
M2_R, M2_ANG = 9.5, (0, 90, 180, 270)   # under the horn arms: 4.8 mm of plate there
PILOT_D, PILOT_DEPTH = 1.6, 3.5
M2_CLEAR, M2_HEAD_D, M2_HEAD_H = 2.3, 4.4, 1.8
M3_CLEAR = 3.4
CB_RAISE = 1.4        # counterbore floor moved from z -3.0 to -4.4
CB_R = 3.25


def ring(r0, r1, z0, z1, seg=192):
    return cyl(r1, z0, z1, 0, 0, seg) - cyl(r0, z0 - 1, z1 + 1, 0, 0, seg)


def pts(r, angs):
    return [(r * np.cos(np.radians(a)), r * np.sin(np.radians(a))) for a in angs]


def circle_centres(mesh, z, rlo, rhi):
    out = []
    for e in mesh.section(plane_origin=[0, 0, z], plane_normal=[0, 0, 1]).discrete:
        x, y = e[:, 0], e[:, 1]
        cx, cy, c = np.linalg.lstsq(np.c_[2 * x, 2 * y, np.ones(len(x))], x * x + y * y, rcond=None)[0]
        r = np.sqrt(c + cx * cx + cy * cy)
        if rlo < r < rhi and np.hypot(cx, cy) > 3:
            out.append((cx, cy))
    return out


def fix_plate(P0, top):
    P = P0 - cyl(20, -5, Z_END)
    P = P + ring(SLOT_R, JOURNAL_D / 2, Z_END, BRG_HI) + ring(SLOT_R, FLANGE_R, BRG_HI, top)
    for x, y in pts(M2_R, M2_ANG):
        P = P - cyl(PILOT_D / 2, Z_END - 1, Z_END + PILOT_DEPTH, x, y, 32)
    return P


def make_cap(inserts):
    z0, z1 = LINK_FACE, BRG_LO
    C = cyl(CAP_D / 2, z0, z1) - cyl(2.6, z0 - 1, z1 + 1, 0, 0, 48)
    C = C - ring(CAP_RELIEF_R, CAP_D / 2 + 1, z1 - 0.3, z1 + 1)
    for x, y in inserts:
        C = C - cyl(M3_CLEAR / 2, z0 - 1, z1 + 1, x, y, 40)
    for x, y in pts(M2_R, M2_ANG):
        C = C - cyl(M2_CLEAR / 2, z0 - 1, z1 + 1, x, y, 32)
    return C


def fix_link(L0, inserts):
    L = L0 - cyl(LINK_BOSS_R, LINK_FACE, 2)
    for x, y in pts(M2_R, M2_ANG):
        L = L - cyl(M2_HEAD_D / 2, LINK_FACE - M2_HEAD_H, LINK_FACE + 1, x, y, 40)
    for x, y in inserts:
        L = L + (cyl(CB_R + 0.05, -3.0 - CB_RAISE, -3.0 + 0.01, x, y, 48) - cyl(M3_CLEAR / 2, -9, 0, x, y, 40))
    return L


def mat(M):
    return '[' + ','.join('[' + ','.join(f'{v:.6f}' for v in row) + ']' for row in M) + ']'


def patch_scad(s, side, Tcap_link):
    """Add the cap ring to the wrist roll link's actuators, right after the horn plate import."""
    plate = f'import("{side}/actuators/wrist_roll/{side}_wrist_roll_hornplate.stl", convexity=10);'
    name = f'{side}/actuators/wrist_roll/{side}_wrist_roll_hornplate_cap.stl'
    if name in s:
        return s
    line = f'\n      color([0.3,0.8,0.3]) multmatrix({mat(Tcap_link)}) import("{name}", convexity=10);'
    i = s.index(plate) + len(plate)
    return s[:i] + line + s[i:]


def main():
    if len(sys.argv) < 2:
        sys.exit(__doc__)
    src = sys.argv[1]
    out = sys.argv[2] if len(sys.argv) > 2 else os.path.join(os.path.dirname(os.path.abspath(__file__)), 'out_wrist_cap')
    os.makedirs(out, exist_ok=True)
    scad = open(os.path.join(src, 'arm_assembly.scad')).read()
    for side in ('left', 'right'):
        W = world(src, side); sys.modules.pop('asm', None)
        Wp = W[f'{side}_wrist_roll_hornplate']; Pi = np.linalg.inv(Wp)
        d = f'{side}/actuators/wrist_roll'
        pf = os.path.join(d, f'{side}_wrist_roll_hornplate.stl')
        pt = trimesh.load(os.path.join(src, pf))
        inserts = circle_centres(pt, 2.0, 1.8, 2.2)
        assert len(inserts) == 4, inserts
        P0 = to_man(pt); P = fix_plate(P0, pt.bounds[1, 2])
        C = make_cap(inserts)
        lk = f'{side}/links/{side}_wrist_roll_link.stl'
        Tl = Pi @ W[f'{side}_wrist_roll_link']
        lt = trimesh.load(os.path.join(src, lk)); lt.apply_transform(Tl)
        L0 = to_man(lt); L = fix_link(L0, inserts)
        outs = [(pf, P, P0), (lk, L.transform(np.linalg.inv(Tl)[:3, :]), L0.transform(np.linalg.inv(Tl)[:3, :]))]
        cp = os.path.join(d, f'{side}_wrist_roll_link.stl')
        a = trimesh.load(os.path.join(src, lk)); b = trimesh.load(os.path.join(src, cp))
        K = kabsch(a.vertices, b.vertices); assert np.abs(trimesh.transform_points(a.vertices, K) - b.vertices).max() < 1e-3
        outs.append((cp, outs[1][1].transform(K[:3, :]), outs[1][2].transform(K[:3, :])))
        # cap ring prints on its flat link-side face: shift so that face is z 0
        S = np.eye(4); S[2, 3] = -LINK_FACE
        outs.append((os.path.join(d, f'{side}_wrist_roll_hornplate_cap.stl'), C.transform(S[:3, :]), None))
        # its pose in the wrist roll link's scad frame = (plate pose there) @ inverse shift
        Tpl = np.array(eval(re.search(r'multmatrix\((\[\[.*?\]\])\) import\("' + re.escape(pf.replace(os.sep, '/')), scad).group(1)))
        scad = patch_scad(scad, side, Tpl @ np.linalg.inv(S))
        print(f'{side}: plate +{(P - P0).volume():.0f} / -{(P0 - P).volume():.0f} mm3, cap ring {C.volume():.0f} mm3, '
              f'link -{(L0 - L).volume():.0f} / +{(L - L0).volume():.0f} mm3')
        for rel, M, M0 in outs:
            t = to_tri(M); t = trimesh.Trimesh(t.vertices, t.faces, process=True)
            os.makedirs(os.path.dirname(os.path.join(out, rel)), exist_ok=True); t.export(os.path.join(out, rel))
            print(f'  {rel}: {"ok" if t.is_watertight and t.body_count == 1 else "CHECK"}  {t.volume / 1000:.2f} cm3')
    open(os.path.join(out, 'arm_assembly.scad'), 'w').write(scad)


if __name__ == '__main__':
    main()
