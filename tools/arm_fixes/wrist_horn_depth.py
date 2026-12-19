"""Wrist pitch and wrist roll horn plates: horn pocket 2 mm deeper, for a servo with a taller spline.

With an MG92B the spline stands about 2 mm further out of the case than on an MG90S, so with the horn
pushed fully onto it the horn plate stood about 2 mm proud (wrist pitch: the yoke ear is pushed out;
wrist roll: the plate can't seat in its 6805, so the cap stands off). The plate itself is fine where it is.

This makes each plate 2 mm thinner under the horn: the horn pocket (hub and arms, same outline as
before) is carried 2 mm further down into the plate, so the horn sits 2 mm deeper and the plate stays
exactly where it was. The outside of the plate, the islands between the horn arms with the M3 insert
holes under them, the centre hole and (wrist roll) the shoulder that sits on the 6805's inner ring are
all unchanged.

Wrist roll only: the plate is the journal for the 6805's inner ring, so the deeper part of the pocket
stops at R_CLIP from the centre and the journal stays whole. Trim the horn arms to that radius.

Run from tools/arm_fixes:  python wrist_horn_depth.py <arms_dir> [out_dir]
Run it once only on a given set of plates (a second run would deepen them again).
Needs numpy, trimesh, manifold3d.
"""
import os, sys, numpy as np, trimesh
from manifold3d import Manifold, CrossSection
from elbow_cable import to_man, to_tri

DEEPEN = 2.0
JOINTS = {
    'wrist_pitch': dict(r_clip=30.0),   # sits in the holder's front ring: arm slots still run out through the rim
    'wrist_roll':  dict(r_clip=11.0),   # 6805 journal (r 12.5) left whole: horn arms trimmed to 11 mm
}


def pocket_floor(M, ztop):
    full = M.slice(1.0).area()
    for z in np.arange(1.0, ztop, 0.02):
        if M.slice(z).area() < 0.75 * full:
            return z - 0.02
    raise RuntimeError('no pocket found')


def deepen(mesh, r_clip):
    M = to_man(mesh); ztop = mesh.bounds[1, 2]
    zf = pocket_floor(M, ztop)
    islands = M.slice(zf + 0.12)                                     # pocket outline at the old floor
    region = CrossSection.circle(r_clip, 128) - islands
    cut = Manifold.extrude(region, DEEPEN + 0.12).translate((0, 0, zf - DEEPEN))
    holes = (Manifold.extrude(CrossSection.circle(mesh.bounds[1, 0] - 0.6, 128) - M.slice(1.0), zf)
             - Manifold.cylinder(zf, 2.6, 2.6, 64))                   # the 4 insert holes (no centre hole)
    gap = min(np.linalg.norm(a - b) for a in np.vstack(cut.slice(zf - 1).to_polygons())[::3]
              for b in np.vstack(holes.slice(zf - 1.5).to_polygons())[::3]) if holes.volume() > 0 else None
    return M - cut, zf, (cut ^ holes).volume(), gap


def main():
    a = sys.argv[1:]
    if not a:
        sys.exit(__doc__)
    src = a[0]; out = a[1] if len(a) > 1 else os.path.join(os.path.dirname(os.path.abspath(__file__)), 'out_wrist_horn')
    for j, J in JOINTS.items():
        for side in ('left', 'right'):
            rel = f'{side}/actuators/{j}/{side}_{j}_hornplate.stl'
            m = trimesh.load(os.path.join(src, rel))
            N, zf, hit, gap = deepen(m, J['r_clip'])
            t = to_tri(N); t.merge_vertices()
            ok = t.is_watertight and t.body_count == 1
            os.makedirs(os.path.dirname(os.path.join(out, rel)), exist_ok=True)
            t.export(os.path.join(out, rel))
            print(f'{rel}: {"ok" if ok else "CHECK"}  pocket floor z {zf:.2f} -> {zf - DEEPEN:.2f} '
                  f'({zf - DEEPEN:.2f} mm left under the horn), removed {to_man(m).volume() - N.volume():.0f} mm3, '
                  f'insert holes cut {hit:.2f} mm3, wall to insert holes ~{gap:.1f} mm')


if __name__ == '__main__':
    main()
