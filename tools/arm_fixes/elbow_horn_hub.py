"""Elbow: horn hub that the forearm is screwed to, so the horn sits 2.16 mm nearer the servo.

Before: the plastic cross horn sat in a pocket in the elbow disc, 3 mm under a 2.16 mm clamp ring, so its
flat face was 7.7 mm from the servo's case top and the spline didn't reach far enough into it.

Now (replaces the elbow clamp):
  horn hub     a solid round hub (R 21.2, HUB_T thick) that sits in a round recess in the elbow disc.
               Its servo-side face has grooves the cross horn drops into (same hub and arm outline as the
               old disc pocket, arms to ARM_R, GROOVE deep), so the horn sits on top of the hub with a
               FLOOR mm solid floor behind its arms. The middle is open right through (APERTURE_D), so
               the horn's geared hub passes through the hub; the servo's spline goes into the horn from
               the servo side. 4 M3 heat-set inserts go into its back face, between the horn arms.
  elbow disc   the old horn pocket and clamp recess become one round recess (R 21.4, HUB_T deep), with a
               BOSS_D x BOSS_ROOM pocket behind its middle for the horn's gear. 4 M3
               clearance holes go from the disc's outer face into the hub's inserts, counterbored for the
               heads. The centre hole, the outside of the disc and everything else are unchanged.
The horn's arms end flush with the disc face; the retaining ring and holder are not touched.

Run from tools/arm_fixes:  python elbow_horn_hub.py <arms_dir> [out_dir]
Run it on the parts with the old clamp (once only). Writes the disc (both copies) and
{side}_elbow_horn_hub.stl; the hub sits HUB_T - 2.16 mm further along the old clamp's -z in arm_assembly.scad.
Needs numpy, trimesh, manifold3d.
"""
import os, sys, numpy as np, trimesh
from manifold3d import Manifold, CrossSection
from elbow_cable import to_man, to_tri, world
from horn_clamps import cyl

# local frame L (the old clamp's frame): z towards the servo, z=0 = old horn top = old recess floor
OLD_FLOOR, FACE, RECESS_R = -3.0, 2.16, 21.4
GROOVE, FLOOR = 3.0, 3.0                   # horn arm thickness; solid floor behind the horn
HUB_T = GROOVE + FLOOR
HUB_R = 21.2
ARM_R = 19.8                               # horn arms end here (snip longer ones)
APERTURE_D = 18.4                          # open middle: the horn's geared hub passes right through the hub
BOSS_D, BOSS_ROOM = 18.8, 3.0             # pocket in the disc behind the hub for the horn's gear to stick into
SCREW_R = 15.0                             # between the horn arms, where the old M2 inserts were
INSERT = dict(d=4.0, depth=4.5)            # M3 heat-set insert (short, e.g. M3 x 4)
CLEAR_D, CB_D, GRIP = 3.4, 6.2, 3.5        # M3 clearance through the disc, head counterbore leaving GRIP mm under the head


def build(src, out):
    for side in ('left', 'right'):
        W = world(src, side)
        rel_e = f'{side}/links/{side}_elbow_link.stl'
        rel_ec = f'{side}/actuators/elbow/{side}_elbow_link.stl'
        rel_h = f'{side}/actuators/elbow/{side}_elbow_horn_hub.stl'
        T = np.linalg.inv(W[f'{side}_elbow_link']) @ W[f'{side}_elbow_horn_clamp']      # L -> link
        E = trimesh.load(os.path.join(src, rel_e))
        El = E.copy(); El.apply_transform(np.linalg.inv(T))
        M = to_man(El)

        holes = [p.mean(0) for p in M.slice(OLD_FLOOR - 0.5).to_polygons() if 13.0 < np.linalg.norm(p.mean(0)) < 17.0]
        assert len(holes) == 4, len(holes)
        pts = [c * SCREW_R / np.linalg.norm(c) for c in holes]
        grooves = CrossSection.circle(ARM_R, 256) ^ (CrossSection.circle(22.0, 256) - M.slice(OLD_FLOOR + 1.5))

        bottom = FACE - HUB_T
        N = M - cyl(RECESS_R, bottom, FACE + 1.0) - cyl(BOSS_D / 2, bottom - BOSS_ROOM, bottom + 0.5, seg=128)
        for x, y in pts:
            loc, _, _ = El.ray.intersects_location([[x, y, -40.0]], [[0, 0, 1.0]])
            outer = loc[:, 2].min()
            N = N - cyl(CLEAR_D / 2, outer - 1.0, bottom + 0.5, x, y, 48)
            N = N - cyl(CB_D / 2, outer - 5.0, bottom - GRIP, x, y, 48)
            print(f'  {side}: screw at r {SCREW_R}: disc {bottom - outer:.1f} mm thick there, counterbore {bottom - GRIP - outer:.1f} deep, '
                  f'{GRIP} mm under the head -> M3x8')
        A = to_tri(N.transform(T[:3, :])); A.merge_vertices()

        # hub in its print frame: back face on the bed (z=0), grooves on top
        H = cyl(HUB_R, 0, HUB_T) - cyl(APERTURE_D / 2, -1, HUB_T + 1, seg=128)
        H = H - Manifold.extrude(grooves, GROOVE + 1).translate((0, 0, FLOOR))
        for x, y in pts:
            H = H - cyl(INSERT['d'] / 2, -1, INSERT['depth'], x, y, 48)
        Ht = to_tri(H); Ht.merge_vertices()

        Ec = trimesh.load(os.path.join(src, rel_ec))
        Ac = A.copy(); Ac.apply_translation(Ec.bounds[0] - E.bounds[0])
        for rel, t in ((rel_e, A), (rel_ec, Ac), (rel_h, Ht)):
            os.makedirs(os.path.dirname(os.path.join(out, rel)), exist_ok=True)
            t.export(os.path.join(out, rel))
            print(f'{rel}: {"ok" if t.is_watertight and t.body_count == 1 else "CHECK"}  {t.volume / 1000:.2f} cm3')
        print(f'  {side}: horn flat face {OLD_FLOOR:.2f} -> {FACE - GROOVE:.2f} (L), {FACE - GROOVE - OLD_FLOOR:.2f} mm nearer the servo; hub L {bottom:.2f}..{FACE:.2f}')


if __name__ == '__main__':
    if len(sys.argv) < 2:
        sys.exit(__doc__)
    build(sys.argv[1], sys.argv[2] if len(sys.argv) > 2 else
          os.path.join(os.path.dirname(os.path.abspath(__file__)), 'out_elbow_hub'))
