"""Lead channel for the elbow servo: a slot down the pocket wall at the spline end.

The elbow servo goes into its holder bottom first, with its plug already pushed out through the lead
hole (elbow_cable.py). Its lead and grommet stick out of the spline end of the case, low down, so as
the servo slides in they drag down the holder's 1.6 mm end wall until they reach the hole.

This cuts a slot straight down that wall, from the wide top of the pocket (where the ears go) down
into the top of the lead hole. The holder's end wall is thinner than the slot is deep, so the slot goes
through it and on into the upper-arm lobe behind it: the same cut is made in the holder and in the
lobe (both copies of the upper arm). Nothing else changes.

Run from tools/arm_fixes:
    python elbow_lead_channel.py <arms_dir> [out_dir]
    python elbow_lead_channel.py check <arms_dir>   # servo + grommet sliding in; walls left round the slot
Re-running on parts that already have the slot changes nothing (the same slot is cut again).
Needs numpy, trimesh, manifold3d.
"""
import os, sys, numpy as np, trimesh
from manifold3d import Manifold
from elbow_cable import to_man, to_tri, world, files, JOINTS, hole_prism

# in the elbow holder's frame: pocket x -20.6..20.2 (spline end at -x), servo goes in along +z from z 0,
# the wide top of the pocket ends at z ~11.5, the lead hole is z 32.6..38.6, the floor starts at z ~39.
SLOT = dict(x_in=-20.3,   # starts just inside the pocket wall (wall face is x -20.6)
            x_out=-25.0,  # 4.4 mm deep from the pocket wall: through the 1.6 mm holder wall, 2.5 mm into the lobe
            w=9.0,        # across the servo (y), centred on the lead hole
            r=1.5,        # corner radius of the two back edges
            z0=9.0, z1=34.0)  # from the open top of the pocket down into the lead hole


def slot_prism(S=SLOT, y_c=0.0):
    L = S['z1'] - S['z0']; cs = []
    for y in (y_c - S['w'] / 2 + S['r'], y_c + S['w'] / 2 - S['r']):
        cs.append(Manifold.cylinder(L, S['r'], S['r'], 32).translate((S['x_out'] + S['r'], y, S['z0'])))
        cs.append(Manifold.cube((0.01, 2 * S['r'], L)).translate((S['x_in'], y - S['r'], S['z0'])))
    return Manifold.batch_hull(cs)


def build(src, out):
    J = JOINTS['elbow']
    for side in ('left', 'right'):
        P = slot_prism()
        W = world(src, side); F = files(side, J)
        T = np.linalg.inv(W[f'{side}_{J["link"]}']) @ W[f'{side}_{J["holder"]}_cartridge']
        C = to_man(trimesh.load(os.path.join(src, F['cart']))); C2 = C - P
        Y = trimesh.load(os.path.join(src, F['arm'])); Ym = to_man(Y); Y2 = Ym - P.transform(T[:3, :])
        for rel, M, old in ((F['cart'], C2, C), (F['arm'], Y2, Ym)):
            t = to_tri(M); t.merge_vertices()
            ok = t.is_watertight and t.body_count == 1
            os.makedirs(os.path.dirname(os.path.join(out, rel)), exist_ok=True)
            t.export(os.path.join(out, rel))
            print(f'{rel}: {"ok" if ok else "CHECK"}  removed {old.volume() - M.volume():.0f} mm3')
        Yc = trimesh.load(os.path.join(src, F['arm_copy']))
        t = to_tri(Y2); t.merge_vertices(); t.apply_translation(Yc.bounds[0] - Y.bounds[0])
        os.makedirs(os.path.dirname(os.path.join(out, F['arm_copy'])), exist_ok=True)
        t.export(os.path.join(out, F['arm_copy']))


def check(arms):
    J = JOINTS['elbow']
    # standard servo case in its home position, and a lead grommet on its spline end, low down
    case = Manifold.cube((40.2, 20.0, 38.4)).translate((-20.4, -10.0, 0.2))
    grommet = Manifold.cube((3.8, 7.0, 4.0)).translate((-24.2, -3.5, 33.6))   # sticks out 3.8 mm
    for side in ('left', 'right'):
        W = world(arms, side); F = files(side, J)
        inv = np.linalg.inv(W[f'{side}_{J["holder"]}_cartridge'])
        C = to_man(trimesh.load(os.path.join(arms, F['cart'])))
        Y = trimesh.load(os.path.join(arms, F['arm'])); Y.apply_transform(inv @ W[f'{side}_{J["link"]}'])
        Ym = to_man(Y); solid = C + Ym
        worst = max(((grommet.translate((0, 0, -d)) ^ solid).volume(), d) for d in np.arange(0, 34.1, 0.5))
        body = max((case.translate((0, 0, -d)) ^ solid).volume() for d in np.arange(0, 34.1, 0.5))
        P = slot_prism()
        print(f'{side}: grommet sliding in hits {worst[0]:.2f} mm3 (worst at {worst[1]:.1f} mm from home); '
              f'servo case hits {body:.2f} mm3; slot still in solid: {(P ^ solid).volume():.2f} mm3')
        # plastic left behind the slot: from points on its back and side faces, ray out to the outside of
        # the upper arm (first exit from the arm's solid)
        Yt = to_tri(Ym - P)
        zs = np.arange(13.0, 32.0, 1.0); out = []
        for d, org in (((-1, 0, 0), lambda z: [(SLOT['x_out'] - 0.05, y, z) for y in np.arange(-3, 3.1, 1.5)]),
                       ((0, 1, 0), lambda z: [(x, SLOT['w'] / 2 + 0.05, z) for x in (-22.6, -24.0)]),
                       ((0, -1, 0), lambda z: [(x, -SLOT['w'] / 2 - 0.05, z) for x in (-22.6, -24.0)])):
            o = np.array([q for z in zs for q in org(z)]); dv = np.tile(d, (len(o), 1)).astype(float)
            loc, idx, _ = Yt.ray.intersects_location(o, dv, multiple_hits=False)
            dist = np.linalg.norm(loc - o[idx], axis=1) if len(idx) else np.array([np.inf])
            out.append(dist.min())
        print(f'   plastic left behind the slot: back {out[0]:.1f} mm, sides {out[1]:.1f} / {out[2]:.1f} mm')


def main():
    a = sys.argv[1:]
    if len(a) > 1 and a[0] == 'check':
        return check(a[1])
    if not a:
        sys.exit(__doc__)
    build(a[0], a[1] if len(a) > 1 else os.path.join(os.path.dirname(os.path.abspath(__file__)), 'out_lead_channel'))


if __name__ == '__main__':
    main()
