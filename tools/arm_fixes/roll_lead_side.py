"""Shoulder roll servo lead hole moved to the shaft end of the servo.

The shoulder pitch link had its plug-sized lead hole (11 x 6 mm) at the end of the shoulder roll servo
AWAY from its shaft (+x end of the shoulder roll holder). The lead on the servos used leaves the SHAFT
end, so:

  * the old hole in the pitch link is filled back in, flush with the outside (rebuilt from the convex
    hull of the link round the hole, which follows the outside there), keeping 0.25 mm off the holder;
  * a hole the same size is cut at the shaft end (-x end, the round end of the link inside the roll
    link's fork): from inside the end of the servo pocket, through the holder's end wall and the link,
    straight out. It sits above the flange screw insert at that end (2.5 mm of link between them).

The old hole through the holder's far end wall is left as it is (it is inside the link and does no harm).

Run from tools/arm_fixes:  python roll_lead_side.py <arms_dir> [out_dir]
    python roll_lead_side.py check <arms_dir>
Needs numpy, trimesh, manifold3d. Run once only, on the link with the hole at the far end.
"""
import os, sys, numpy as np, trimesh
from manifold3d import Manifold, CrossSection, JoinType
from yaw_6803 import to_man, to_tri
from elbow_cable import world

# in the shoulder roll holder's frame (spline along +z at x -8.75, servo case x -19..21.5, case bottom z 0)
OLD = dict(x0=31.0, x1=60.0, y=5.9, z0=3.0, z1=10.2)      # the old hole (11 x 6.5, z 3.3..9.8) + margin
NEW = dict(x_in=-25.5, x_out=-60.0, w=11.0, z0=13.5, z1=19.5, r=1.5)
CLEAR = 0.25


def box(x0, x1, y0, y1, z0, z1):
    xa, xb = sorted((x0, x1))
    return Manifold.cube((xb - xa, y1 - y0, z1 - z0)).translate((xa, y0, z0))


def new_hole():
    cs = CrossSection.square((NEW['w'] - 2 * NEW['r'], NEW['z1'] - NEW['z0'] - 2 * NEW['r'])).translate(
        (-NEW['w'] / 2 + NEW['r'], NEW['z0'] + NEW['r'])).offset(NEW['r'], JoinType.Round, 2.0, 24)
    L = NEW['x_in'] - NEW['x_out']
    # extrude along +z in (y, z) section, then turn so the extrusion runs along -x
    m = cs.extrude(L)                       # (u=y, v=z, w)
    M = np.array([[0, 0, -1, NEW['x_in']], [1, 0, 0, 0], [0, 1, 0, 0]], float)   # w -> -x, u -> y, v -> z
    return m.transform(M)


def dilated(C, d):
    out = C
    for v in [(d, 0, 0), (-d, 0, 0), (0, d, 0), (0, -d, 0), (0, 0, d), (0, 0, -d)]:
        out = out + C.translate(v)
    return out


def edit(Lm, C):
    chunk = Lm ^ box(26.0, 60.0, -12.0, 12.0, -1.0, 14.0)
    fill = (chunk.hull() ^ box(OLD['x0'], OLD['x1'], -OLD['y'], OLD['y'], OLD['z0'], OLD['z1'])) - dilated(C, CLEAR)
    H = new_hole()
    return Lm + fill - H, C - H, fill, H


def run(src, out):
    for side in ('left', 'right'):
        W = world(src, side); sys.modules.pop('asm', None)
        rel = f'{side}/links/{side}_shoulder_pitch_link.stl'
        relc = f'{side}/actuators/shoulder_roll/{side}_shoulder_roll_cartridge.stl'
        T = np.linalg.inv(W[f'{side}_shoulder_roll_cartridge']) @ W[f'{side}_shoulder_pitch_link']
        Lm = to_man(trimesh.load(os.path.join(src, rel))).transform(T[:3, :])
        C = to_man(trimesh.load(os.path.join(src, relc)))
        L2, C2, fill, H = edit(Lm, C)
        print(f'{side}: filled {(L2 - Lm).volume():.0f} mm3 at the far end, cut {(Lm - L2).volume():.0f} mm3 from the link '
              f'and {(C - C2).volume():.0f} mm3 from the holder at the shaft end')
        for r, M in ((rel, L2.transform(np.linalg.inv(T)[:3, :])), (relc, C2)):
            t = to_tri(M); t = trimesh.Trimesh(t.vertices, t.faces, process=True)
            os.makedirs(os.path.dirname(os.path.join(out, r)), exist_ok=True)
            t.export(os.path.join(out, r))
            print(f'  {r}: {"ok" if t.is_watertight and t.body_count == 1 else "CHECK"}  {t.volume / 1000:.2f} cm3')


if __name__ == '__main__':
    if len(sys.argv) < 2:
        sys.exit(__doc__)
    run(sys.argv[1], sys.argv[2] if len(sys.argv) > 2 else
        os.path.join(os.path.dirname(os.path.abspath(__file__)), 'out_roll_lead'))
